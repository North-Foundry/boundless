use std::fmt::{Display, Formatter};

use thiserror::Error;

use crate::{Address, InstructionSelector, ModalGroupId, SourceSpan};

/// Structured semantic resolution failure.
#[derive(Clone, Debug, Error, PartialEq)]
pub struct ResolveError {
    kind: Box<ResolveErrorKind>,
    span: SourceSpan,
    word_index: Option<usize>,
    instruction: Option<String>,
}

impl ResolveError {
    /**
     * Attach a resolution error to one source word.
     */
    pub(super) fn at_word(
        kind: ResolveErrorKind,
        span: SourceSpan,
        word_index: usize,
        instruction: Option<&InstructionSelector>,
    ) -> Self {
        Self {
            kind: Box::new(kind),
            span,
            word_index: Some(word_index),
            instruction: instruction.map(ToString::to_string),
        }
    }

    /**
     * Borrow the semantic error classification.
     */
    pub fn kind(&self) -> &ResolveErrorKind {
        self.kind.as_ref()
    }

    /**
     * Return the offending source span.
     */
    pub fn span(&self) -> SourceSpan {
        self.span
    }

    /**
     * Return the offending word index within its block.
     */
    pub fn word_index(&self) -> Option<usize> {
        self.word_index
    }

    /**
     * Borrow the instruction associated with the failure, when available.
     */
    pub fn instruction(&self) -> Option<&str> {
        self.instruction.as_deref()
    }
}

impl Display for ResolveError {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(
            formatter,
            "{} at line {}, column {}",
            self.kind,
            self.span.line(),
            self.span.column()
        )?;
        if let Some(instruction) = &self.instruction {
            write!(formatter, " (instruction {instruction})")?;
        }
        Ok(())
    }
}

/// Semantic error categories with source word ownership.
#[derive(Clone, Debug, PartialEq)]
pub enum ResolveErrorKind {
    /// An instruction rejected its resolved arguments.
    InstructionValidation {
        /// Stable instruction diagnostic code.
        code: &'static str,
    },
    /// No registered selector claimed a word that looks like an instruction.
    UnknownInstruction {
        /// Rendered offending word.
        word: String,
    },
    /// A parameter word was not owned by any selected or active instruction.
    UnknownParameter {
        /// Unclaimed address.
        address: Address,
    },
    /// The same instruction selector appeared twice in one block.
    DuplicateInstruction {
        /// Repeated selector.
        selector: InstructionSelector,
    },
    /// Two words supplied the same parameter to one instruction.
    DuplicateParameter {
        /// Repeated address.
        address: Address,
        /// Instruction description.
        instruction: String,
    },
    /// A required parameter was absent and had no default.
    MissingRequiredParameter {
        /// Missing address.
        address: Address,
        /// Instruction description.
        instruction: String,
    },
    /// A value could not be converted exactly to the declared scalar kind.
    InvalidParameterType {
        /// Parameter address.
        address: Address,
        /// Instruction description.
        instruction: String,
        /// Conversion detail.
        message: String,
    },
    /// A value was outside its declared inclusive range.
    InvalidParameterValue {
        /// Parameter address.
        address: Address,
        /// Instruction description.
        instruction: String,
        /// Validation detail.
        message: String,
    },
    /// Multiple instructions could own one parameter word.
    AmbiguousParameter {
        /// Contested address.
        address: Address,
        /// Candidate instruction descriptions.
        candidates: Vec<String>,
    },
    /// Two explicit instructions in one block belong to the same modal group.
    ModalConflict {
        /// Group identifier.
        group: ModalGroupId,
        /// First selected instruction.
        first: InstructionSelector,
        /// Conflicting second instruction.
        second: InstructionSelector,
    },
    /// A word selected an address-selector instruction but violated its inline kind.
    InvalidInlineArgument {
        /// Instruction description.
        instruction: String,
        /// Conversion detail.
        message: String,
    },
}

impl Display for ResolveErrorKind {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InstructionValidation { code } => {
                write!(formatter, "instruction validation failed: {code}")
            }
            Self::UnknownInstruction { word } => {
                write!(formatter, "unknown instruction word {word}")
            }
            Self::UnknownParameter { address } => {
                write!(formatter, "unknown or unexpected parameter {address}")
            }
            Self::DuplicateInstruction { selector } => {
                write!(formatter, "instruction {selector} appears more than once")
            }
            Self::DuplicateParameter {
                address,
                instruction,
            } => write!(
                formatter,
                "duplicate parameter {address} for instruction {instruction}"
            ),
            Self::MissingRequiredParameter {
                address,
                instruction,
            } => write!(
                formatter,
                "missing required parameter {address} for instruction {instruction}"
            ),
            Self::InvalidParameterType {
                address,
                instruction,
                message,
            } => write!(
                formatter,
                "invalid parameter {address} for instruction {instruction}: {message}"
            ),
            Self::InvalidParameterValue {
                address,
                instruction,
                message,
            } => write!(
                formatter,
                "invalid value for parameter {address} of instruction {instruction}: {message}"
            ),
            Self::AmbiguousParameter {
                address,
                candidates,
            } => write!(
                formatter,
                "parameter {address} is claimed by multiple instructions: {}",
                candidates.join(", ")
            ),
            Self::ModalConflict {
                group,
                first,
                second,
            } => write!(
                formatter,
                "modal group {group} contains both {first} and {second}"
            ),
            Self::InvalidInlineArgument {
                instruction,
                message,
            } => write!(
                formatter,
                "invalid inline argument for instruction {instruction}: {message}"
            ),
        }
    }
}
