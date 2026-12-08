/// Lifecycle of a motion executor.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExecutionState {
    Idle,
    Running,
    Paused,
    Completed,
    Faulted,
}
