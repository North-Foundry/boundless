use std::fmt::{Display, Formatter};

use boundless_gcode::SourceSpan;
use thiserror::Error;

/// Machine-readable compilation or instruction diagnostic.
/// Locations are one-based; zero denotes configuration without a source word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Diagnostic {
    /// Stable identifier suitable for application-side localization.
    pub code: &'static str,
    /// One-based source line, or zero for a configuration error.
    pub line: usize,
    /// One-based source column, or zero for a configuration error.
    pub column: usize,
}

impl Diagnostic {
    /**
     * Attach a stable diagnostic code to an exact source span.
     */
    pub(crate) fn at(code: &'static str, span: SourceSpan) -> Self {
        Self {
            code,
            line: span.line(),
            column: span.column(),
        }
    }

    /**
     * Report a setup failure without inventing a source location.
     */
    pub(crate) fn configuration(code: &'static str) -> Self {
        Self {
            code,
            line: 0,
            column: 0,
        }
    }
}

impl Display for Diagnostic {
    /**
     * Format stable code and location without a localized backend message.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(formatter, "{} at {}:{}", self.code, self.line, self.column)
    }
}

impl std::error::Error for Diagnostic {}

/// Producer failures. Cancellation through the callback is successful.
#[derive(Debug, Error)]
pub enum RuntimeError {
    /// Another producer owns this machine's programmed state.
    #[error("a stateful program is already running")]
    Busy,
    /// Program lifetime setup failed.
    #[error(transparent)]
    State(#[from] boundless_sdk::state::Error),
    /// A motion limit or the logical cycle is invalid.
    #[error("limits must be finite and positive, and cycle must be nonzero")]
    InvalidLimits,
    /// The initial positions contain a nonfinite value or have the wrong dimension.
    #[error("initial position must match the configured axes and be finite")]
    InvalidInitialPosition,
    /// A dialect handler failed while preparing commands.
    #[error(transparent)]
    Diagnostic(#[from] Diagnostic),
    /// The streaming planner rejected an operation.
    #[error(transparent)]
    Streaming(#[from] boundless_sdk::StreamingError),
    /// A prepared execution operation failed.
    #[error(transparent)]
    Preparation(#[from] boundless_sdk::PreparationError),
    /// The virtual machine failed without an instruction diagnostic.
    #[error(transparent)]
    Vm(#[from] boundless_vm::VmError),
    /// The virtual machine could not be initialized.
    #[error(transparent)]
    VmInitialization(#[from] boundless_vm::VmInitError),
    /// The motion executor reported a fault in its prepared outcome.
    #[error("motion execution fault: {0}")]
    MotionFault(String),
    /// A completed step consumed no time while executable work remained.
    #[error("runtime made no progress while executable work remained")]
    NoProgress,
}
