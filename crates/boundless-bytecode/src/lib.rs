//! Typed, in-memory bytecode for compiled Boundless programs.
//!
//! This crate owns a domain-independent representation only. It does not parse
//! a source language, execute instructions, or define a finalized binary
//! encoding. Programs are structural containers whose instruction semantics are
//! interpreted by a future virtual machine.
//!
//! A [`ProgramBuilder`] registers constants, declares local slots, and appends
//! instructions. [`ProgramBuilder::build`] consumes the builder and validates
//! every index and the terminating halt instruction. A valid program therefore
//! contains no out-of-range constant, local, or jump references; additional
//! runtime conditions such as stack depth and local initialization are not
//! analyzed.
//!
//! Values support the complete `f64` domain, including NaN, infinities, and
//! signed zero. Floating-point equality follows standard Rust `f64` semantics:
//! NaN is unequal to itself and `-0.0` equals `0.0`. Structural bytecode
//! validity does not imply numerical validity for a specific application
//! domain.
//!
//! ```
//! use boundless_bytecode::{Instruction, Program, Value};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut builder = Program::builder();
//! let forty_two = builder.add_constant(Value::Integer(42))?;
//! let result = builder.declare_local()?;
//! builder.push(Instruction::PushConstant(forty_two))?;
//! builder.push(Instruction::StoreLocal(result))?;
//! builder.push(Instruction::Halt)?;
//!
//! let program = builder.build()?;
//! assert_eq!(program.constants(), &[Value::Integer(42)]);
//! assert_eq!(program.local_count(), 1);
//! # Ok(())
//! # }
//! ```
//!
//! Programs may also carry an immutable host import table. [`Instruction::CallHost`]
//! refers to an entry by its program-local index rather than a globally
//! hardcoded identifier. Import names and [`HostFunctionSignature`] metadata are
//! resolved into program-local dispatch tables by host registries in
//! `boundless-vm`; this crate performs no host binding. [`Value::value_type`]
//! returns the canonical [`ValueType`] descriptor shared by signatures and
//! runtime validation.
//!
//! The example constructs the instruction sequence `PUSH_CONSTANT 0`,
//! `STORE_LOCAL 0`, `HALT`.
#![forbid(unsafe_code)]

mod builder;
mod error;
mod host;
mod instruction;
mod limits;
mod program;
mod value;

pub use builder::ProgramBuilder;
pub use error::ValidationError;
pub use host::{HostFunctionSignature, HostImport};
pub use instruction::Instruction;
pub use program::Program;
pub use value::{Value, ValueType};
