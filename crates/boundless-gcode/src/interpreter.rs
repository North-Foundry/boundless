use std::fmt::{Display, Formatter};

use crate::{
    Block, Dialect, InstructionError, InstructionSelector, ModalState, Program, ResolveError,
    ResolvedBlock, SourceSpan,
};

/// Summary of one successfully executed block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BlockExecutionReport {
    span: SourceSpan,
    instructions_executed: usize,
}

impl BlockExecutionReport {
    /**
     * Return the executed source line span.
     */
    pub fn span(self) -> SourceSpan {
        self.span
    }

    /**
     * Return the number of instruction handlers invoked.
     */
    pub fn instructions_executed(self) -> usize {
        self.instructions_executed
    }
}

/// Summary of a successful program execution.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ExecutionReport {
    blocks_executed: usize,
    instructions_executed: usize,
}

impl ExecutionReport {
    /**
     * Return the number of successfully executed blocks.
     */
    pub fn blocks_executed(self) -> usize {
        self.blocks_executed
    }

    /**
     * Return the number of instruction handlers invoked.
     */
    pub fn instructions_executed(self) -> usize {
        self.instructions_executed
    }
}

/// Failure while resolving or executing one block.
#[derive(Clone, Debug, PartialEq)]
pub struct BlockError {
    span: SourceSpan,
    kind: Box<BlockErrorKind>,
}

/// Whether a block failed during resolution or instruction execution.
#[derive(Clone, Debug, PartialEq)]
pub enum BlockErrorKind {
    /// Semantic resolution rejected the complete block.
    Resolve(ResolveError),
    /// A resolved handler reported an execution failure.
    Instruction {
        /// Selector of the failing instruction.
        selector: InstructionSelector,
        /// Handler failure.
        error: InstructionError,
    },
}

impl BlockError {
    /**
     * Create a resolution-stage block error.
     */
    fn resolve(span: SourceSpan, error: ResolveError) -> Self {
        Self {
            span,
            kind: Box::new(BlockErrorKind::Resolve(error)),
        }
    }

    /**
     * Create an instruction-stage block error.
     */
    fn instruction(
        span: SourceSpan,
        selector: InstructionSelector,
        error: InstructionError,
    ) -> Self {
        Self {
            span,
            kind: Box::new(BlockErrorKind::Instruction { selector, error }),
        }
    }

    /**
     * Borrow the block source span.
     */
    pub fn span(&self) -> SourceSpan {
        self.span
    }

    /**
     * Borrow the failure classification.
     */
    pub fn kind(&self) -> &BlockErrorKind {
        self.kind.as_ref()
    }
}

impl Display for BlockError {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(
            formatter,
            "block at line {}, column {}: {}",
            self.span.line(),
            self.span.column(),
            self.kind
        )
    }
}

impl std::error::Error for BlockError {
    /**
     * Expose the underlying block failure.
     */
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(self.kind.as_ref())
    }
}

impl Display for BlockErrorKind {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Resolve(error) => error.fmt(formatter),
            Self::Instruction { selector, error } => {
                write!(formatter, "instruction {selector} failed: {error}")
            }
        }
    }
}

impl std::error::Error for BlockErrorKind {
    /**
     * Expose the underlying resolution or instruction failure.
     */
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Resolve(error) => Some(error),
            Self::Instruction { error, .. } => Some(error),
        }
    }
}

/// Program-level execution failure with block identity.
#[derive(Clone, Debug, PartialEq)]
pub enum InterpreterError {
    /// The program stopped at the failing zero-based block index.
    Block {
        /// Zero-based block index.
        block_index: usize,
        /// Block failure.
        error: Box<BlockError>,
    },
}

impl Display for InterpreterError {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Block { block_index, error } => {
                write!(formatter, "program block {block_index}: {error}")
            }
        }
    }
}

impl std::error::Error for InterpreterError {
    /**
     * Expose the failing block.
     */
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Block { error, .. } => Some(error.as_ref()),
        }
    }
}

/// Per-session parser-independent G-code interpreter.
pub struct Interpreter<'dialect, C> {
    dialect: &'dialect Dialect<C>,
    state: ModalState,
}

impl<'dialect, C> Interpreter<'dialect, C> {
    /**
     * Start a session with the dialect's configured initial modal state.
     */
    pub fn new(dialect: &'dialect Dialect<C>) -> Self {
        Self {
            dialect,
            state: dialect.initial_state().clone(),
        }
    }

    /**
     * Borrow the dialect used by this session.
     */
    pub fn dialect(&self) -> &'dialect Dialect<C> {
        self.dialect
    }

    /**
     * Borrow the current persistent modal state.
     */
    pub fn modal_state(&self) -> &ModalState {
        &self.state
    }

    /**
     * Discard all modal progress and restore the dialect's initial state.
     */
    pub fn reset_modal_state(&mut self) {
        self.state = self.dialect.initial_state().clone();
    }

    /**
     * Resolve one block without mutating this session's modal state.
     */
    pub fn resolve_block(&self, block: &Block) -> Result<ResolvedBlock, BlockError> {
        self.dialect
            .resolve_block(block, &self.state)
            .map_err(|error| BlockError::resolve(block.span(), error))
    }

    /**
     * Resolve and execute one block, committing modal changes only after success.
     */
    pub fn execute_block(
        &mut self,
        block: &Block,
        context: &mut C,
    ) -> Result<BlockExecutionReport, BlockError> {
        let resolved = self.resolve_block(block)?;
        let mut instructions_executed = 0;
        for instruction in resolved.instructions() {
            self.dialect
                .instruction_at(instruction.instruction_index)
                .execute(instruction.arguments(), context)
                .map_err(|error| {
                    BlockError::instruction(block.span(), instruction.selector().clone(), error)
                })?;
            instructions_executed += 1;
        }
        self.state = resolved.resulting_state().clone();
        Ok(BlockExecutionReport {
            span: block.span(),
            instructions_executed,
        })
    }

    /**
     * Execute every block in source order, stopping at the first failure.
     */
    pub fn execute(
        &mut self,
        program: &Program,
        context: &mut C,
    ) -> Result<ExecutionReport, InterpreterError> {
        let mut blocks_executed = 0;
        let mut instructions_executed = 0;
        for (block_index, block) in program.blocks().iter().enumerate() {
            let report =
                self.execute_block(block, context)
                    .map_err(|error| InterpreterError::Block {
                        block_index,
                        error: Box::new(error),
                    })?;
            blocks_executed += 1;
            instructions_executed += report.instructions_executed();
        }
        Ok(ExecutionReport {
            blocks_executed,
            instructions_executed,
        })
    }
}
