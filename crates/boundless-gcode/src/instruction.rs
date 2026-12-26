use std::fmt::{Display, Formatter};

use crate::{Arguments, Block, InstructionDefinition, SourceSpan};

/// Consumer-defined execution behavior for one registered instruction.
///
/// Implementations are object-safe and may be composed into a [`crate::Dialect`].
/// The definition is separate from execution so a manufacturer can reuse a
/// standard definition with a proprietary handler.
pub trait Instruction<C>: Send + Sync {
    /**
     * Borrow the declarative metadata registered with the dialect.
     */
    fn definition(&self) -> &InstructionDefinition;

    /**
     * Mark a handler that must defer exactly one task to the execution host.
     * The runtime records this capability when linking the dialect.
     */
    fn executable(&self) -> bool {
        false
    }

    /// Contribute state declarations and requirements without receiving authority.
    fn declare_states(&self, _component: &mut boundless_state::Component) {}

    /// Validate instruction-specific arguments before execution.
    fn validate(
        &self,
        _arguments: &Arguments,
        _block: &Block,
    ) -> Result<(), (&'static str, SourceSpan)> {
        Ok(())
    }

    /// Initialize this handler's context when its modal selection is initially active.
    fn initialize(&self, _context: &mut C) {}

    /**
     * Execute a fully resolved and validated instruction.
     */
    fn execute(&self, arguments: &Arguments, context: &mut C) -> Result<(), InstructionError>;
}

/// Structured failure raised by an instruction handler.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct InstructionError {
    code: &'static str,
    message: String,
    source: Option<String>,
}

impl InstructionError {
    /**
     * Create a handler failure with a stable diagnostic code.
     */
    pub fn new(code: &'static str, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
            source: None,
        }
    }

    /**
     * Retain a lower-level diagnostic as readable context.
     */
    pub fn with_source(mut self, source: impl Display) -> Self {
        self.source = Some(source.to_string());
        self
    }

    /**
     * Borrow the stable diagnostic code.
     */
    pub fn code(&self) -> &'static str {
        self.code
    }

    /**
     * Borrow the human-readable description.
     */
    pub fn message(&self) -> &str {
        &self.message
    }

    /**
     * Borrow optional lower-level context.
     */
    pub fn source_text(&self) -> Option<&str> {
        self.source.as_deref()
    }
}

impl Display for InstructionError {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(formatter, "{}: {}", self.code, self.message)?;
        if let Some(source) = &self.source {
            write!(formatter, " ({source})")?;
        }
        Ok(())
    }
}

impl std::error::Error for InstructionError {}
