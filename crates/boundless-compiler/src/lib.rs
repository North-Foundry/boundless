//! Compile parsed G-code and a caller-supplied dialect into unlinked bytecode.
//!
//! Each host call passes a zero-based index into the compiled program's
//! invocation table. Each entry holds the resolved instruction, its arguments
//! and the source span. Bind the named import to a function that accepts one
//! integer and returns no values. Keep the table alongside the bytecode and
//! dispatch using the same dialect used for compilation.
//!
//! # Example
//!
//! Parse and compile a source program using an application-supplied dialect.
//!
//! ```
//! use boundless_compiler::{CompiledProgram, compile, gcode::{Dialect, Parser}};
//!
//! fn compile_source<Context>(
//!     source_text: &str,
//!     dialect: &Dialect<Context>,
//! ) -> Result<CompiledProgram, Box<dyn std::error::Error>> {
//!     let source_program = Parser::new().parse(source_text)?;
//!     Ok(compile(&source_program, dialect, "application.dispatch")?)
//! }
//! ```

#![forbid(unsafe_code)]

mod compilation;

/// Input types for parsing source and defining custom G-code dialects.
pub use boundless_gcode as gcode;
pub use compilation::{
    CompileError, CompiledProgram, Invocation, compile, compile_from_state, compile_with_validation,
};
