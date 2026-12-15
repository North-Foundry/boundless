use std::fmt::{Display, Formatter};

use boundless_bytecode::Value;

/// A program-local host function import index passed to [`Host::invoke`].
///
/// The index identifies an entry in the executing program's immutable host
/// import table. The supplied host implementation must correspond to that
/// program's import order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct HostFunctionId(u32);

impl HostFunctionId {
    /**
     * Create a host function identifier from a program-local import index.
     */
    pub const fn new(index: u32) -> Self {
        Self(index)
    }

    /**
     * Return the program-local import index.
     */
    pub const fn index(self) -> u32 {
        self.0
    }
}

/// A lightweight, host-defined numeric error code.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct HostError(u32);

impl HostError {
    /**
     * Create a host error from a host-defined numeric code.
     */
    pub const fn new(code: u32) -> Self {
        Self(code)
    }

    /**
     * Return the host-defined numeric code.
     */
    pub const fn code(self) -> u32 {
        self.0
    }
}

impl Display for HostError {
    /**
     * Format the host error code as a stable decimal value.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(formatter, "host error {}", self.0)
    }
}

/// The result of one host function invocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HostOutcome {
    /// The invocation completed successfully and every declared result is set.
    ///
    /// Completion can represent acceptance into a future queue rather than
    /// physical completion of downstream work. Every slot in the supplied
    /// result storage must contain `Some(value)` matching the declared return
    /// type; a `None` slot faults the VM with
    /// [`VmError::UninitializedHostResult`](crate::VmError::UninitializedHostResult).
    Completed,
    /// The host cannot accept the invocation yet.
    ///
    /// The host must not have committed externally observable effects for this
    /// invocation. Partial result writes are discarded: every result slot is
    /// reset to `None` before the next attempt. The VM leaves the call
    /// uncommitted and retries the same invocation on a later execution call.
    WouldBlock,
    /// The host reports a failure that faults the VM without committing partial
    /// results.
    Failed(HostError),
}

/// A domain-independent interface for functions invoked by `CallHost`.
///
/// Implementations correspond to a program's host import table by
/// [`HostFunctionId`] index. The VM never performs name-based lookups during
/// execution and passes no access to its operand stack, local storage, or
/// program counter.
pub trait Host {
    /**
     * Invoke one program-local host function.
     *
     * Arguments are borrowed in declared order from the operand stack.
     * `results` has exactly the declared return count and every slot is `None`
     * before each invocation. A host returning [`HostOutcome::Completed`] must
     * explicitly set every slot to `Some(value)` matching the declared return
     * type. Leaving any slot `None` or writing a value of the wrong type faults
     * the VM without committing the call. A host returning
     * [`HostOutcome::WouldBlock`] or [`HostOutcome::Failed`] cannot leak partial
     * result values into a later invocation.
     */
    fn invoke(
        &mut self,
        function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome;
}
