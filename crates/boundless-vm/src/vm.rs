use std::sync::Arc;

use boundless_bytecode::{Instruction, Program, Value};

use crate::VmConfig;
use crate::error::{VmError, VmInitError, VmResource};
use crate::execution::{RunOutcome, StepOutcome, StopReason};
use crate::host::{Host, HostFunctionId, HostOutcome};
use crate::state::VmStatus;

/// A bounded, resumable virtual machine for one immutable bytecode program.
///
/// # Invariants
///
/// The VM preserves these properties across public execution boundaries:
///
/// - The loaded program is immutable and structurally validated.
/// - The program counter addresses an existing instruction.
/// - The operand stack never exceeds `config.max_stack_depth`.
/// - Local storage length equals the program's declared local count and never
///   changes during execution.
/// - Stack and local storage capacities do not grow after initialization and
///   are retained by [`VirtualMachine::reset`].
/// - Host result storage is preallocated from the program's maximum declared
///   return count, reused across invocations, logically uninitialized with
///   `None` before every call, and does not grow at runtime.
/// - Halted and faulted VMs cannot advance until reset.
/// - Failing instructions leave the program counter, stack, and locals
///   unchanged; successful instructions commit their effects exactly once.
///   Host backpressure leaves the call uncommitted, while host failures do not
///   roll back external side effects.
/// - Bounded execution never exceeds its instruction budget, and a zero budget
///   leaves ready or suspended execution state unchanged.
pub struct VirtualMachine {
    program: Arc<Program>,
    program_counter: usize,
    stack: Vec<Value>,
    locals: Vec<Option<Value>>,
    host_results: Vec<Option<Value>>,
    status: VmStatus,
    config: VmConfig,
}

impl VirtualMachine {
    /**
     * Create a ready VM and reserve all configured execution storage.
     *
     * The program's declared local count is checked before local storage is
     * allocated. Every local is initialized to `None`. Operand-stack storage is
     * reserved according to `config.max_stack_depth` but begins empty. Host
     * result storage is reserved from the program's maximum declared return
     * count and logically uninitialized with `None` before every invocation.
     * A completed host call must initialize every declared result slot; missing
     * initialization faults with [`VmError::UninitializedHostResult`].
     *
     * # Errors
     *
     * Returns [`VmInitError::LocalLimitExceeded`] when the program declares more
     * locals than configured, [`VmInitError::HostResultLimitExceeded`] when a
     * declared host return count exceeds the stack limit, or
     * [`VmInitError::AllocationFailed`] when initial storage cannot be reserved.
     */
    pub fn new(program: Arc<Program>, config: VmConfig) -> Result<Self, VmInitError> {
        let declared_local_count = program.local_count();
        let local_count =
            usize::try_from(declared_local_count).map_err(|_| VmInitError::LocalLimitExceeded {
                local_count: declared_local_count,
                max_locals: config.max_locals,
            })?;
        if local_count > config.max_locals {
            return Err(VmInitError::LocalLimitExceeded {
                local_count: declared_local_count,
                max_locals: config.max_locals,
            });
        }

        let max_host_results = program
            .host_imports()
            .iter()
            .map(|import| import.signature().return_count())
            .max()
            .unwrap_or(0);
        if max_host_results > config.max_stack_depth {
            return Err(VmInitError::HostResultLimitExceeded {
                result_count: max_host_results,
                max_stack_depth: config.max_stack_depth,
            });
        }

        let mut locals = Vec::new();
        locals
            .try_reserve_exact(local_count)
            .map_err(|_| VmInitError::AllocationFailed {
                resource: VmResource::Locals,
                requested: local_count,
            })?;
        locals.resize(local_count, None);

        let mut host_results = Vec::new();
        host_results
            .try_reserve_exact(max_host_results)
            .map_err(|_| VmInitError::AllocationFailed {
                resource: VmResource::HostResults,
                requested: max_host_results,
            })?;
        host_results.resize(max_host_results, None);

        let mut stack = Vec::new();
        stack
            .try_reserve_exact(config.max_stack_depth)
            .map_err(|_| VmInitError::AllocationFailed {
                resource: VmResource::Stack,
                requested: config.max_stack_depth,
            })?;

        Ok(Self {
            program,
            program_counter: 0,
            stack,
            locals,
            host_results,
            status: VmStatus::Ready,
            config,
        })
    }

    /**
     * Execute at most one instruction.
     *
     * A successful non-terminal instruction leaves the VM suspended. Executing
     * `Halt` leaves the program counter on the halt instruction and marks the VM
     * halted. Calling this method on a halted VM returns
     * [`StepOutcome::Halted`] without modifying state. Calling it on a faulted
     * VM returns [`VmError::InvalidExecutionState`] without modifying state.
     * A host call has no host available through this method and faults with
     * [`VmError::MissingHost`].
     */
    pub fn step(&mut self) -> Result<StepOutcome, VmError> {
        let mut host = NoHost;
        self.step_with_invoker(&mut host)
    }

    /**
     * Execute at most one instruction with a host for `CallHost`.
     *
     * A host call returning [`HostOutcome::WouldBlock`] leaves the instruction
     * uncommitted, keeps the VM suspended, and returns
     * [`StepOutcome::HostWouldBlock`]. A failed or invalid host invocation
     * faults the VM. The host is accepted by generic reference so concrete
     * implementations can be monomorphized while trait-object hosts remain
     * supported through `Host + ?Sized`.
     */
    pub fn step_with_host<H: Host + ?Sized>(
        &mut self,
        host: &mut H,
    ) -> Result<StepOutcome, VmError> {
        let mut invoker = HostAdapter { host };
        self.step_with_invoker(&mut invoker)
    }

    /**
     * Execute one instruction through the selected host access strategy.
     */
    fn step_with_invoker<H: HostInvoker>(&mut self, host: &mut H) -> Result<StepOutcome, VmError> {
        match self.status {
            VmStatus::Halted => return Ok(StepOutcome::Halted),
            VmStatus::Faulted => {
                return Err(VmError::InvalidExecutionState {
                    status: self.status,
                });
            }
            VmStatus::Ready | VmStatus::Suspended => {}
        }

        match self.execute_current_instruction(host) {
            Ok(StepOutcome::Advanced) => {
                self.status = VmStatus::Suspended;
                Ok(StepOutcome::Advanced)
            }
            Ok(StepOutcome::HostWouldBlock) => {
                self.status = VmStatus::Suspended;
                Ok(StepOutcome::HostWouldBlock)
            }
            Ok(StepOutcome::Halted) => {
                self.status = VmStatus::Halted;
                Ok(StepOutcome::Halted)
            }
            Err(error) => {
                self.status = VmStatus::Faulted;
                Err(error)
            }
        }
    }

    /**
     * Execute no more than the supplied instruction budget.
     *
     * The budget bounds instruction count, not elapsed wall-clock time. `Halt`
     * counts as one instruction when first executed. Execution stops
     * immediately after the budget is consumed, after `Halt` executes, or after
     * an error. A halted VM returns
     * [`StopReason::Halted`] with zero executed instructions. A faulted VM
     * returns [`VmError::InvalidExecutionState`]. A zero budget leaves ready or
     * suspended execution state unchanged. Host calls require
     * [`VirtualMachine::run_with_host`]; encountering one through this method
     * faults with [`VmError::MissingHost`].
     */
    pub fn run(&mut self, instruction_budget: usize) -> Result<RunOutcome, VmError> {
        let mut host = NoHost;
        self.run_with_invoker(instruction_budget, &mut host)
    }

    /**
     * Execute a bounded instruction sequence with a host for `CallHost`.
     *
     * The budget bounds instruction counts, not elapsed time. A host call
     * returning [`HostOutcome::WouldBlock`] stops the call immediately, is not
     * counted as executed, and leaves the VM suspended at that instruction.
     * Previously completed instructions remain committed and are not repeated
     * when execution resumes. A host failure or invalid invocation faults the
     * VM and returns the typed error. Concrete host implementations are
     * monomorphized through the generic parameter; `dyn Host` trait objects
     * remain supported because the parameter is `Host + ?Sized`.
     */
    pub fn run_with_host<H: Host + ?Sized>(
        &mut self,
        instruction_budget: usize,
        host: &mut H,
    ) -> Result<RunOutcome, VmError> {
        let mut invoker = HostAdapter { host };
        self.run_with_invoker(instruction_budget, &mut invoker)
    }

    /**
     * Execute a bounded loop through the selected host access strategy.
     */
    fn run_with_invoker<H: HostInvoker>(
        &mut self,
        instruction_budget: usize,
        host: &mut H,
    ) -> Result<RunOutcome, VmError> {
        match self.status {
            VmStatus::Halted => {
                return Ok(RunOutcome {
                    executed_instructions: 0,
                    reason: StopReason::Halted,
                });
            }
            VmStatus::Faulted => {
                return Err(VmError::InvalidExecutionState {
                    status: self.status,
                });
            }
            VmStatus::Ready | VmStatus::Suspended => {}
        }

        let mut executed_instructions = 0;
        while executed_instructions < instruction_budget {
            match self.execute_current_instruction(host) {
                Ok(StepOutcome::Advanced) => executed_instructions += 1,
                Ok(StepOutcome::Halted) => {
                    executed_instructions += 1;
                    self.status = VmStatus::Halted;
                    return Ok(RunOutcome {
                        executed_instructions,
                        reason: StopReason::Halted,
                    });
                }
                Ok(StepOutcome::HostWouldBlock) => {
                    self.status = VmStatus::Suspended;
                    return Ok(RunOutcome {
                        executed_instructions,
                        reason: StopReason::HostWouldBlock,
                    });
                }
                Err(error) => {
                    self.status = VmStatus::Faulted;
                    return Err(error);
                }
            }
        }

        if executed_instructions > 0 {
            self.status = VmStatus::Suspended;
        }
        Ok(RunOutcome {
            executed_instructions,
            reason: StopReason::BudgetExhausted,
        })
    }

    /**
     * Reset execution state while preserving the program, configuration, and
     * allocated capacities, and resetting every host result slot to `None` in
     * place.
     */
    pub fn reset(&mut self) {
        self.program_counter = 0;
        self.stack.clear();
        self.locals.fill(None);
        self.host_results.fill(None);
        self.status = VmStatus::Ready;
    }

    /**
     * Return the current execution status.
     */
    pub fn status(&self) -> VmStatus {
        self.status
    }

    /**
     * Return the index of the next instruction to execute.
     *
     * After successful termination, the program counter points at `Halt`. After
     * a fault, it points at the instruction that failed.
     */
    pub fn program_counter(&self) -> usize {
        self.program_counter
    }

    /**
     * Borrow the operand stack from bottom to top.
     */
    pub fn stack(&self) -> &[Value] {
        &self.stack
    }

    /**
     * Borrow every local slot, including uninitialized slots.
     */
    pub fn locals(&self) -> &[Option<Value>] {
        &self.locals
    }

    /**
     * Borrow the immutable program shared by this VM.
     */
    pub fn program(&self) -> &Program {
        self.program.as_ref()
    }

    /**
     * Report whether this VM executes the supplied immutable program allocation.
     */
    pub(crate) fn shares_program_arc(&self, program: &Arc<Program>) -> bool {
        Arc::ptr_eq(&self.program, program)
    }

    /**
     * Borrow this VM's configured resource limits.
     */
    pub fn config(&self) -> &VmConfig {
        &self.config
    }

    /**
     * Execute the instruction addressed by the current program counter.
     */
    // `run` invokes this for every instruction. Without inlining, release
    // builds emit a function call and callee-save frame per instruction; the
    // single implementation is kept inline at the public execution entry points.
    #[inline(always)]
    fn execute_current_instruction<H: HostInvoker>(
        &mut self,
        host: &mut H,
    ) -> Result<StepOutcome, VmError> {
        let Some(instruction) = self
            .program
            .instructions()
            .get(self.program_counter)
            .copied()
        else {
            return Err(VmError::InvalidProgramCounter {
                program_counter: self.program_counter,
                instruction_count: self.program.instructions().len(),
            });
        };

        match instruction {
            Instruction::Nop => {
                let next = next_program_counter(self.program_counter, self.program.as_ref())?;
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::PushConstant(constant_index) => {
                if self.stack.len() >= self.config.max_stack_depth {
                    return Err(VmError::StackOverflow {
                        program_counter: self.program_counter,
                        max_stack_depth: self.config.max_stack_depth,
                    });
                }
                let Some(value) = usize::try_from(constant_index)
                    .ok()
                    .and_then(|index| self.program.constants().get(index))
                    .copied()
                else {
                    return Err(VmError::InvalidConstantReference {
                        program_counter: self.program_counter,
                        constant_index,
                        constant_count: self.program.constants().len(),
                    });
                };
                let next = next_program_counter(self.program_counter, self.program.as_ref())?;
                self.stack.push(value);
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::LoadLocal(local_index) => {
                let Some(local) = usize::try_from(local_index)
                    .ok()
                    .and_then(|index| self.locals.get(index))
                else {
                    return Err(VmError::InvalidLocalReference {
                        program_counter: self.program_counter,
                        local_index,
                        local_count: self.locals.len(),
                    });
                };
                let Some(value) = *local else {
                    return Err(VmError::UninitializedLocal {
                        program_counter: self.program_counter,
                        local_index,
                    });
                };
                if self.stack.len() >= self.config.max_stack_depth {
                    return Err(VmError::StackOverflow {
                        program_counter: self.program_counter,
                        max_stack_depth: self.config.max_stack_depth,
                    });
                }
                let next = next_program_counter(self.program_counter, self.program.as_ref())?;
                self.stack.push(value);
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::StoreLocal(local_index) => {
                // Underflow takes precedence over local-reference validation.
                // The later checked `pop` prevents panic paths; the optimizer
                // may merge these length checks in release builds.
                if self.stack.is_empty() {
                    return Err(VmError::StackUnderflow {
                        program_counter: self.program_counter,
                    });
                }
                let Some(local) = usize::try_from(local_index)
                    .ok()
                    .and_then(|index| self.locals.get_mut(index))
                else {
                    return Err(VmError::InvalidLocalReference {
                        program_counter: self.program_counter,
                        local_index,
                        local_count: self.locals.len(),
                    });
                };
                let next = next_program_counter(self.program_counter, self.program.as_ref())?;
                let Some(value) = self.stack.pop() else {
                    return Err(VmError::StackUnderflow {
                        program_counter: self.program_counter,
                    });
                };
                *local = Some(value);
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::Jump(target_index) => {
                self.program_counter = self.jump_target(target_index)?;
                Ok(StepOutcome::Advanced)
            }
            Instruction::JumpIfFalse(target_index) => {
                let Some(value) = self.stack.last().copied() else {
                    return Err(VmError::StackUnderflow {
                        program_counter: self.program_counter,
                    });
                };
                let condition = match value {
                    Value::Bool(condition) => condition,
                    other => {
                        return Err(VmError::InvalidConditionType {
                            program_counter: self.program_counter,
                            actual: other.value_type(),
                        });
                    }
                };
                let next = if condition {
                    next_program_counter(self.program_counter, self.program.as_ref())?
                } else {
                    self.jump_target(target_index)?
                };
                let _ = self.stack.pop();
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::CallHost(host_import_index) => {
                self.execute_host_call(host, host_import_index)
            }
            Instruction::Halt => Ok(StepOutcome::Halted),
        }
    }

    /**
     * Validate and execute a host call without committing it before all checks pass.
     */
    // Keep host validation inline with the interpreter: an out-of-line call in
    // the dispatch loop prevented LLVM from hoisting hot-loop state and caused
    // a measured 50-190% regression on non-host instruction workloads.
    #[inline(always)]
    fn execute_host_call<H: HostInvoker>(
        &mut self,
        host: &mut H,
        host_import_index: u32,
    ) -> Result<StepOutcome, VmError> {
        let program_counter = self.program_counter;
        let host_import_count = self.program.host_imports().len();
        let Some(import) = usize::try_from(host_import_index)
            .ok()
            .and_then(|index| self.program.host_imports().get(index))
        else {
            return Err(VmError::InvalidHostImport {
                program_counter,
                function_index: host_import_index,
                host_import_count,
            });
        };
        let signature = import.signature();
        let parameter_types = signature.parameter_types();
        let return_types = signature.return_types();
        let argument_count = parameter_types.len();
        let result_count = return_types.len();

        let stack_len = self.stack.len();
        if stack_len < argument_count {
            return Err(VmError::InsufficientHostArguments {
                program_counter,
                function_index: host_import_index,
                required: argument_count,
                available: stack_len,
            });
        }
        let argument_start = stack_len - argument_count;
        let Some(arguments) = self.stack.get(argument_start..) else {
            return Err(VmError::InsufficientHostArguments {
                program_counter,
                function_index: host_import_index,
                required: argument_count,
                available: stack_len,
            });
        };
        for (argument_index, (&argument, &expected)) in
            arguments.iter().zip(parameter_types.iter()).enumerate()
        {
            let actual = argument.value_type();
            if actual != expected {
                return Err(VmError::InvalidHostArgumentType {
                    program_counter,
                    function_index: host_import_index,
                    argument_index,
                    expected,
                    actual,
                });
            }
        }

        let result_stack_depth =
            argument_start
                .checked_add(result_count)
                .ok_or(VmError::StackOverflow {
                    program_counter,
                    max_stack_depth: self.config.max_stack_depth,
                })?;
        if result_stack_depth > self.config.max_stack_depth {
            return Err(VmError::StackOverflow {
                program_counter,
                max_stack_depth: self.config.max_stack_depth,
            });
        }

        let next_program_counter = next_program_counter(program_counter, self.program.as_ref())?;

        let outcome = if result_count == 0 {
            host.invoke(HostFunctionId::new(host_import_index), arguments, &mut [])
        } else {
            let Some(results) = self.host_results.get_mut(..result_count) else {
                return Err(VmError::InvalidHostResultStorage {
                    program_counter,
                    required: result_count,
                    capacity: self.host_results.len(),
                });
            };
            results.fill(None);
            host.invoke(HostFunctionId::new(host_import_index), arguments, results)
        };
        let Some(outcome) = outcome else {
            return Err(VmError::MissingHost {
                program_counter,
                function_index: host_import_index,
            });
        };

        match outcome {
            HostOutcome::WouldBlock => Ok(StepOutcome::HostWouldBlock),
            HostOutcome::Failed(error) => Err(VmError::HostFailed {
                program_counter,
                function_index: host_import_index,
                error,
            }),
            HostOutcome::Completed => {
                if result_count > 0 {
                    let mut first_type_mismatch = None;
                    for (result_index, &expected) in return_types.iter().enumerate() {
                        let Some(result) = self.host_results[result_index] else {
                            return Err(VmError::UninitializedHostResult {
                                program_counter,
                                function_index: host_import_index,
                                result_index,
                            });
                        };
                        let actual = result.value_type();
                        if actual != expected && first_type_mismatch.is_none() {
                            first_type_mismatch = Some((result_index, expected, actual));
                        }
                    }
                    if let Some((result_index, expected, actual)) = first_type_mismatch {
                        return Err(VmError::InvalidHostResultType {
                            program_counter,
                            function_index: host_import_index,
                            result_index,
                            expected,
                            actual,
                        });
                    }
                }
                self.stack.truncate(argument_start);
                for result in self.host_results[..result_count].iter().flatten() {
                    self.stack.push(*result);
                }
                self.program_counter = next_program_counter;
                Ok(StepOutcome::Advanced)
            }
        }
    }

    /**
     * Resolve an absolute jump target against the instruction sequence.
     */
    fn jump_target(&self, target_index: u32) -> Result<usize, VmError> {
        let instruction_count = self.program.instructions().len();
        usize::try_from(target_index)
            .ok()
            .filter(|index| *index < instruction_count)
            .ok_or(VmError::InvalidJumpTarget {
                program_counter: self.program_counter,
                target_index,
                instruction_count,
            })
    }
}

/**
 * Host access strategy used by the shared instruction execution engine.
 */
trait HostInvoker {
    /**
     * Invoke a host function, returning `None` when no host is available.
     */
    fn invoke(
        &mut self,
        function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> Option<HostOutcome>;
}

/**
 * Host access strategy for execution methods that do not accept a host.
 */
struct NoHost;

impl HostInvoker for NoHost {
    /**
     * Report that no host implementation is available.
     */
    fn invoke(
        &mut self,
        _function: HostFunctionId,
        _arguments: &[Value],
        _results: &mut [Option<Value>],
    ) -> Option<HostOutcome> {
        None
    }
}

/**
 * Host access strategy that forwards to a borrowed host implementation.
 */
struct HostAdapter<'host, H: Host + ?Sized> {
    host: &'host mut H,
}

impl<H: Host + ?Sized> HostInvoker for HostAdapter<'_, H> {
    /**
     * Forward a validated invocation to the borrowed host.
     */
    fn invoke(
        &mut self,
        function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> Option<HostOutcome> {
        Some(self.host.invoke(function, arguments, results))
    }
}

/**
 * Advance a program counter, constructing overflow metadata only on failure.
 */
fn next_program_counter(program_counter: usize, program: &Program) -> Result<usize, VmError> {
    program_counter
        .checked_add(1)
        .ok_or_else(|| VmError::InvalidProgramCounter {
            program_counter,
            instruction_count: program.instructions().len(),
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use boundless_bytecode::{HostFunctionSignature, HostImport, Instruction, Value, ValueType};

    /**
     * Verifies execution and reset retain preallocated vector capacities.
     */
    #[test]
    fn reset_preserves_allocated_capacities() {
        let program = Arc::new(
            Program::new(
                vec![
                    Instruction::PushConstant(0),
                    Instruction::StoreLocal(0),
                    Instruction::PushConstant(0),
                    Instruction::Halt,
                ],
                vec![Value::Integer(1)],
                4,
            )
            .unwrap(),
        );
        let config = VmConfig {
            max_stack_depth: 8,
            max_locals: 4,
        };
        let mut vm = VirtualMachine::new(program, config).unwrap();
        let stack_capacity = vm.stack.capacity();
        let locals_capacity = vm.locals.capacity();

        assert!(stack_capacity >= 8);
        assert!(locals_capacity >= 4);

        for _ in 0..64 {
            vm.reset();
            assert_eq!(vm.stack.capacity(), stack_capacity);
            assert_eq!(vm.locals.capacity(), locals_capacity);

            vm.run(3).unwrap();
            assert_eq!(vm.stack(), &[Value::Integer(1)]);
            assert_eq!(vm.locals()[0], Some(Value::Integer(1)));
            assert_eq!(vm.stack.capacity(), stack_capacity);
            assert_eq!(vm.locals.capacity(), locals_capacity);
        }

        vm.reset();
        assert_eq!(vm.stack.capacity(), stack_capacity);
        assert_eq!(vm.locals.capacity(), locals_capacity);
    }

    /**
     * Verifies host result storage is preallocated, cleared in place, and reused.
     */
    #[test]
    fn host_result_storage_is_preallocated_and_reset_in_place() {
        let signature =
            HostFunctionSignature::new(Vec::new(), vec![ValueType::Integer, ValueType::Bool]);
        let import = HostImport::new("result_pair", signature);
        let program = Arc::new(
            Program::new_with_host_imports(vec![Instruction::Halt], Vec::new(), 0, vec![import])
                .unwrap(),
        );
        let mut vm = VirtualMachine::new(
            program,
            VmConfig {
                max_stack_depth: 2,
                max_locals: 0,
            },
        )
        .unwrap();
        let capacity = vm.host_results.capacity();
        assert_eq!(vm.host_results.len(), 2);
        assert!(capacity >= 2);

        vm.host_results[0] = Some(Value::Integer(5));
        vm.host_results[1] = Some(Value::Bool(true));
        vm.reset();

        assert_eq!(vm.host_results, vec![None, None]);
        assert_eq!(vm.host_results.capacity(), capacity);
    }
}
