//! Extensible word-address G-code infrastructure.
//!
//! This crate separates syntax, semantic resolution, and execution. It parses
//! any sequence of address-number words without knowing which instructions a
//! dialect supports, resolves a parsed block against a dialect, and invokes
//! consumer-defined handlers with validated arguments.
//!
//! The crate has no dependency on the Boundless motion kernel or on any
//! particular machine. Standard instructions and motion integration live in
//! `boundless-standard::gcode` and `boundless-standard::dialects`.
//! Handlers can declare state requirements through [`Instruction::declare_states`].
//!
//! # Supported syntax
//!
//! Each line is a block of words. A word is one or more ASCII letters followed
//! by an optional sign and a decimal literal. Spaces and tabs separate words
//! when needed; compact forms such as `G01X10` are accepted. Inline `;` comments
//! and parenthesized `(...)` comments are supported. Parenthesized comments may
//! not nest or span lines. Scientific notation is deliberately unsupported, so
//! `X1E3` is two words, `X1` and `E3`.
//!
//! # Responsibilities
//!
//! * [`Parser`] produces [`Program`] blocks containing raw words and spans.
//! * [`InstructionDefinition`] declares selectors, parameters, validation, and
//!   execution ordering metadata.
//! * [`Dialect`] registers instruction implementations and modal groups.
//! * [`Interpreter`] owns per-session modal state, resolves complete blocks, and
//!   invokes handlers.
//!
//! Parsing and interpretation are independently accessible. Parse during setup
//! or between motion segments; do not lex or resolve G-code in a real-time
//! interpolation loop.
//!
//! ```
//! use boundless_gcode::Parser;
//!
//! let program = Parser::new().parse("G01 X10 Y20\nM36 E101")?;
//! assert_eq!(program.blocks().len(), 2);
//! assert_eq!(program.blocks()[0].words()[0].address().as_str(), "G");
//! assert_eq!(program.blocks()[0].words()[0].value().canonical(), "1");
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! A dialect is composed from concrete instruction values. Definitions are
//! declarative and can be reused independently from their handlers:
//!
//! ```
//! use boundless_gcode::{
//!     Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, Parameter,
//! };
//!
//! struct M36 { definition: InstructionDefinition }
//! impl Instruction<()> for M36 {
//!     fn definition(&self) -> &InstructionDefinition { &self.definition }
//!     fn execute(&self, arguments: &Arguments, _context: &mut ())
//!         -> Result<(), InstructionError>
//!     {
//!         arguments.integer("E").map_err(|error| {
//!             InstructionError::new("custom.invalid_e", "invalid E").with_source(error)
//!         })?;
//!         Ok(())
//!     }
//! }
//!
//! let definition = InstructionDefinition::builder("M36")
//!     .parameter(Parameter::integer("E").required())
//!     .build()?;
//! let dialect = Dialect::<()>::builder("custom")
//!     .instruction(M36 { definition })
//!     .build()?;
//! assert_eq!(dialect.definitions().count(), 1);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! Resolution rejects ambiguous ownership instead of assigning parameters by
//! proximity. For example, `G01 X10 M36 E101 Y20` binds X and Y to G01 and E to
//! M36 when both definitions are registered. Active modal instructions may claim
//! otherwise unmatched parameters only when their group enables implicit
//! invocation.
//!
//! # Unsupported syntax
//!
//! Variables, expressions, macros, loops, subprograms, canned cycles, program
//! delimiters, block skip, scientific notation, and a configurable grammar
//! engine are out of scope. Unknown instructions and parameters are accepted by
//! the parser and rejected during semantic resolution.
#![forbid(unsafe_code)]

mod address;
mod arguments;
mod ast;
mod definition;
mod dialect;
mod instruction;
mod interpreter;
mod number;
mod parser;
mod source;

pub use address::{Address, AddressError};
pub use arguments::{ArgumentError, ArgumentGroup, ArgumentOrigin, Arguments, GroupArgument};
pub use ast::{Block, Program, Word};
pub use definition::ModalGroupId;
pub use definition::{
    InstructionDefinition, InstructionDefinitionBuilder, InstructionSelector, Parameter,
    ParameterDefinition, ParameterGroupDefinition, ParameterGroupId, ParameterKind, ParameterValue,
    SchemaError, ValueError,
};
pub use dialect::{
    Dialect, DialectBuilder, InvocationOrigin, ModalGroup, ModalGroupInfo, ModalState,
    ResolveError, ResolveErrorKind, ResolvedBlock, ResolvedInstruction,
};
pub use instruction::{Instruction, InstructionError};
pub use interpreter::{
    BlockError, BlockErrorKind, BlockExecutionReport, ExecutionReport, Interpreter,
    InterpreterError,
};
pub use number::{InstructionCode, NumberError, NumericLiteral};
pub use parser::{ParseError, ParseErrorKind, Parser};
pub use source::SourceSpan;
