use std::ops::Deref;
use std::sync::Arc;

use boundless_bytecode::{Program, Value};
use thiserror::Error;

use crate::host::{Host, HostError, HostFunctionId, HostOutcome};
use crate::registry::HostHandler;
use crate::{RunOutcome, StepOutcome, VirtualMachine, VmConfig, VmError, VmInitError};

/// Reserved host error code reported for an out-of-range linked dispatch index.
///
/// Safe linked execution validates every program-local index before dispatch,
/// so this code is a defensive result for an internal or direct adapter misuse.
/// Application handlers must not use this code for their own failures.
pub const INVALID_DISPATCH_ERROR: HostError = HostError::new(u32::MAX);

/// An immutable, program-bound host dispatch table produced by linking.
///
/// The linked host owns a shared immutable [`Program`] and one resolved handler
/// per program import in program-local order. It contains no symbolic names at
/// execution time and remains valid if the originating registry is changed or
/// dropped.
pub struct LinkedHost<C> {
    program: Arc<Program>,
    handlers: Vec<HostHandler<C>>,
}

impl<C> LinkedHost<C> {
    /**
     * Construct a linked host from an owned program snapshot and handler table.
     */
    pub(crate) fn new(program: Arc<Program>, handlers: Vec<HostHandler<C>>) -> Self {
        Self { program, handlers }
    }

    /**
     * Borrow the immutable program bound to this dispatch table.
     */
    pub fn program(&self) -> &Program {
        self.program.as_ref()
    }

    /**
     * Return the number of resolved handlers in program-local import order.
     */
    pub fn import_count(&self) -> usize {
        self.handlers.len()
    }

    /**
     * Create a virtual machine whose program identity is exactly the one bound
     * to this linked host.
     *
     * The returned wrapper exposes linked [`run`](LinkedVirtualMachine::run)
     * and [`step`](LinkedVirtualMachine::step) operations that forward to the
     * existing generic [`Host`] execution path. Construction uses the VM's
     * existing preallocation rules; linked execution introduces no additional
     * heap allocation.
     *
     * # Errors
     *
     * Returns the same initialization errors as [`VirtualMachine::new`].
     */
    pub fn virtual_machine(
        &self,
        config: VmConfig,
    ) -> Result<LinkedVirtualMachine<'_, C>, VmInitError> {
        let vm = VirtualMachine::new(Arc::clone(&self.program), config)?;
        Ok(LinkedVirtualMachine { linked: self, vm })
    }
}

/// A rejection while binding a linked dispatch table to an existing VM.
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum HostBindingError {
    /// The VM executes a different immutable program allocation.
    #[error("linked host functions do not match the virtual machine program")]
    IncompatibleProgram,
}

/// A virtual machine paired with its program-bound linked host and execution
/// context.
///
/// This is the safe linked execution API. A linked machine always executes the
/// exact immutable program allocation used during linking, either because it
/// was created by [`LinkedHost::virtual_machine`] or because
/// [`LinkedVirtualMachine::from_virtual_machine`] verified pointer identity
/// once before execution. No program or import-table scan occurs per
/// instruction, and no caller-supplied VM can be paired with an incompatible
/// dispatch table.
///
/// The wrapper dereferences to [`VirtualMachine`] for read-only inspection of
/// status, program counter, stack, locals, program, and configuration. Use
/// [`run`](Self::run), [`step`](Self::step), and [`reset`](Self::reset) to
/// execute or reset while preserving the linked binding.
pub struct LinkedVirtualMachine<'linked, C> {
    linked: &'linked LinkedHost<C>,
    vm: VirtualMachine,
}

impl<'linked, C> LinkedVirtualMachine<'linked, C> {
    /**
     * Bind a linked host to an already constructed virtual machine.
     *
     * Compatibility is checked once using immutable program allocation
     * identity. A structurally equal program in a separate allocation is
     * rejected because it is not the exact program that was linked.
     *
     * # Errors
     *
     * Returns [`HostBindingError::IncompatibleProgram`] when the VM does not
     * execute the same program allocation bound to `linked`.
     */
    pub fn from_virtual_machine(
        linked: &'linked LinkedHost<C>,
        vm: VirtualMachine,
    ) -> Result<Self, HostBindingError> {
        if !vm.shares_program_arc(&linked.program) {
            return Err(HostBindingError::IncompatibleProgram);
        }
        Ok(Self { linked, vm })
    }

    /**
     * Execute a bounded instruction sequence using the linked handlers and the
     * supplied application context.
     *
     * This delegates to the existing VM host-call path: arguments and results
     * are forwarded as borrowed slices, replayed calls receive the same
     * arguments, and `WouldBlock` leaves the call uncommitted and returns
     * [`StopReason::HostWouldBlock`](crate::StopReason::HostWouldBlock) with
     * no automatic retry.
     */
    pub fn run(
        &mut self,
        instruction_budget: usize,
        context: &mut C,
    ) -> Result<RunOutcome, VmError> {
        let handlers = self.linked.handlers.as_slice();
        let mut host = LinkedHostAdapter { handlers, context };
        self.vm.run_with_host(instruction_budget, &mut host)
    }

    /**
     * Execute at most one instruction using the linked handlers and context.
     */
    pub fn step(&mut self, context: &mut C) -> Result<StepOutcome, VmError> {
        let handlers = self.linked.handlers.as_slice();
        let mut host = LinkedHostAdapter { handlers, context };
        self.vm.step_with_host(&mut host)
    }

    /**
     * Reset the wrapped VM while preserving its program, configuration, and
     * allocated capacities and retaining the linked host binding.
     */
    pub fn reset(&mut self) {
        self.vm.reset();
    }

    /**
     * Borrow the wrapped virtual machine for read-only inspection.
     */
    pub fn virtual_machine(&self) -> &VirtualMachine {
        &self.vm
    }
}

impl<C> Deref for LinkedVirtualMachine<'_, C> {
    type Target = VirtualMachine;

    /**
     * Borrow the wrapped virtual machine.
     */
    fn deref(&self) -> &Self::Target {
        &self.vm
    }
}

/// Adapter that presents a linked dispatch table through the generic [`Host`]
/// contract while supplying the application context.
struct LinkedHostAdapter<'handlers, 'context, C> {
    handlers: &'handlers [HostHandler<C>],
    context: &'context mut C,
}

impl<C> Host for LinkedHostAdapter<'_, '_, C> {
    /**
     * Index the resolved handler table directly and forward borrowed argument
     * and result storage to the selected handler.
     */
    fn invoke(
        &mut self,
        function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome {
        let Some(index) = usize::try_from(function.index()).ok() else {
            return HostOutcome::Failed(INVALID_DISPATCH_ERROR);
        };
        let Some(handler) = self.handlers.get(index) else {
            return HostOutcome::Failed(INVALID_DISPATCH_ERROR);
        };
        handler(self.context, arguments, results)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Complete a valid dispatch without modifying result storage.
     */
    fn valid_handler(
        _context: &mut (),
        _arguments: &[Value],
        _results: &mut [Option<Value>],
    ) -> HostOutcome {
        HostOutcome::Completed
    }

    /**
     * Verifies out-of-range dispatch indices return a typed failure without
     * panicking or allocating.
     */
    #[test]
    fn invalid_dispatch_indices_return_failed_without_panicking() {
        let mut valid_context = ();
        let handlers: [HostHandler<()>; 1] = [valid_handler];
        let mut adapter = LinkedHostAdapter {
            handlers: &handlers,
            context: &mut valid_context,
        };
        assert_eq!(
            adapter.invoke(HostFunctionId::new(0), &[], &mut []),
            HostOutcome::Completed
        );
        assert_eq!(
            adapter.invoke(HostFunctionId::new(1), &[], &mut []),
            HostOutcome::Failed(INVALID_DISPATCH_ERROR)
        );
        assert_eq!(
            adapter.invoke(HostFunctionId::new(u32::MAX), &[], &mut []),
            HostOutcome::Failed(INVALID_DISPATCH_ERROR)
        );

        let mut empty_context = ();
        let mut empty = LinkedHostAdapter::<()> {
            handlers: &[],
            context: &mut empty_context,
        };
        assert_eq!(
            empty.invoke(HostFunctionId::new(0), &[], &mut []),
            HostOutcome::Failed(INVALID_DISPATCH_ERROR)
        );
    }
}
