/// The result of executing at most one instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StepOutcome {
    /// A non-terminal instruction executed and the VM is suspended.
    Advanced,
    /// `Halt` completed or the VM was already halted.
    Halted,
    /// A host call returned `WouldBlock`; the instruction remains uncommitted.
    HostWouldBlock,
}

/// Why a bounded execution call returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StopReason {
    /// The instruction budget was consumed before termination, including a zero budget.
    BudgetExhausted,
    /// The VM was already halted or `Halt` executed during this call.
    Halted,
    /// A host call returned `WouldBlock`; its instruction was not counted.
    HostWouldBlock,
}

/// The number of instructions executed and why bounded execution stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RunOutcome {
    /// Number of successfully executed instructions in this call.
    pub executed_instructions: usize,
    /// Reason execution returned control.
    pub reason: StopReason,
}
