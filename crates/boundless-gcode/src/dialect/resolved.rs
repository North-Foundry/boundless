use super::modal::ModalState;
use crate::{Arguments, InstructionSelector, SourceSpan};

/// One validated instruction invocation in execution order.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedInstruction {
    selector: InstructionSelector,
    arguments: Arguments,
    origin: InvocationOrigin,
    pub(crate) instruction_index: usize,
    pub(super) order_priority: i32,
    pub(super) order_source: usize,
}

impl ResolvedInstruction {
    /**
     * Borrow the selected instruction identity.
     */
    pub fn selector(&self) -> &InstructionSelector {
        &self.selector
    }

    /**
     * Borrow fully validated arguments.
     */
    pub fn arguments(&self) -> &Arguments {
        &self.arguments
    }

    /**
     * Report whether the instruction was written or inferred from modal state.
     */
    pub fn origin(&self) -> InvocationOrigin {
        self.origin
    }

    /**
     * Return the declared ordering priority.
     */
    pub fn execution_priority(&self) -> i32 {
        self.order_priority
    }

    /**
     * Build one resolved instruction in deterministic output order.
     */
    pub(super) fn new(
        selector: InstructionSelector,
        arguments: Arguments,
        origin: InvocationOrigin,
        instruction_index: usize,
        order_priority: i32,
        order_source: usize,
    ) -> Self {
        Self {
            selector,
            arguments,
            origin,
            instruction_index,
            order_priority,
            order_source,
        }
    }
}

/// A complete semantically resolved block with its resulting modal state.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedBlock {
    span: SourceSpan,
    instructions: Vec<ResolvedInstruction>,
    resulting_state: ModalState,
}

impl ResolvedBlock {
    /**
     * Borrow the source line span.
     */
    pub fn span(&self) -> SourceSpan {
        self.span
    }

    /**
     * Borrow instructions in deterministic execution order.
     */
    pub fn instructions(&self) -> &[ResolvedInstruction] {
        &self.instructions
    }

    /**
     * Borrow the modal state that becomes active after successful execution.
     */
    pub fn resulting_state(&self) -> &ModalState {
        &self.resulting_state
    }

    /**
     * Consume this block and return its source span, ordered instructions, and
     * resulting modal state without cloning their contents.
     */
    pub fn into_parts(self) -> (SourceSpan, Vec<ResolvedInstruction>, ModalState) {
        (self.span, self.instructions, self.resulting_state)
    }

    /**
     * Build a resolved block from ordered instructions and its resulting modal state.
     */
    pub(super) fn new(
        span: SourceSpan,
        instructions: Vec<ResolvedInstruction>,
        resulting_state: ModalState,
    ) -> Self {
        Self {
            span,
            instructions,
            resulting_state,
        }
    }
}

/// Whether an instruction was explicit or inferred from modal state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InvocationOrigin {
    /// The selector appeared as a word in the block.
    Explicit {
        /// Zero-based word index of the selector.
        word_index: usize,
    },
    /// The active modal instruction claimed the block's parameters.
    Implicit {
        /// Zero-based index of the first claimed parameter word.
        word_index: usize,
    },
}

impl InvocationOrigin {
    /**
     * Return the source word index used for deterministic ordering.
     */
    pub fn word_index(self) -> usize {
        match self {
            Self::Explicit { word_index } | Self::Implicit { word_index } => word_index,
        }
    }
}
