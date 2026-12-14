use std::fmt::{Display, Formatter};

/// The lifecycle state of a virtual machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VmStatus {
    /// Initialized or reset and not yet executed.
    Ready,
    /// Execution is suspended with preserved context after a successful
    /// non-terminal instruction or host backpressure.
    Suspended,
    /// `Halt` executed successfully; no instruction may execute until reset.
    Halted,
    /// Execution failed; no instruction may execute until reset.
    Faulted,
}

impl Display for VmStatus {
    /**
     * Format the status as a stable lowercase label.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Ready => formatter.write_str("ready"),
            Self::Suspended => formatter.write_str("suspended"),
            Self::Halted => formatter.write_str("halted"),
            Self::Faulted => formatter.write_str("faulted"),
        }
    }
}
