//! Domain-independent, bounded bytecode execution.
//!
//! This crate executes programs produced by `boundless-bytecode`. It owns no
//! source-language, CNC, motion, hardware, or planner concepts. The current
//! instruction set consists only of `Nop`, `PushConstant`, `LoadLocal`,
//! `StoreLocal`, `Jump`, `JumpIfFalse`, `CallHost`, and `Halt`.
//!
//! # Execution model
//!
//! [`VirtualMachine`] is a stack machine. Constants are pushed onto a contiguous
//! operand stack, locals occupy indexed `Option<Value>` slots, and the program
//! counter indexes the immutable instruction slice directly. Every value uses
//! the `boundless-bytecode` [`Value`](boundless_bytecode::Value) type without
//! numerical conversion.
//!
//! # Program ownership
//!
//! A VM stores an [`Arc<Program>`](std::sync::Arc) and never clones the program.
//! Independent VM instances can share one immutable program while owning
//! separate stacks, locals, program counters, statuses, and configurations.
//!
//! # Resource limits
//!
//! [`VmConfig`] bounds the maximum operand-stack depth and the number of local
//! slots. The VM checks the declared local count before allocating local
//! storage, initializes all locals as uninitialized, reserves operand-stack
//! capacity during construction, and never grows the stack past the configured
//! limit. [`VmConfig::default`] allows 1,024 stack values and 4,096 locals; zero
//! limits are valid.
//!
//! # Incremental execution
//!
//! [`VirtualMachine::step`] executes at most one instruction.
//! [`VirtualMachine::run`] executes at most an explicit instruction budget and
//! returns when the budget is exhausted or `Halt` executes. `Halt` counts as
//! one executed instruction. Budgets bound instruction counts rather than
//! elapsed wall-clock time. Execution contexts survive across calls, so a
//! suspended VM resumes at its current program counter with its existing stack
//! and locals. Suspension here is a synchronous return from a bounded call, not
//! asynchronous host-call suspension or background execution.
//!
//! Programs containing `CallHost` use [`VirtualMachine::step_with_host`] or
//! [`VirtualMachine::run_with_host`] with a [`Host`] implementation matching
//! the program's import table by numeric program-local index. A host returning
//! [`HostOutcome::WouldBlock`] leaves the call uncommitted, keeps arguments and
//! locals intact, suspends the VM, and causes `run_with_host` to return
//! [`StopReason::HostWouldBlock`] immediately. Calling the non-host methods on
//! a host instruction returns [`VmError::MissingHost`].
//!
//! # Execution states
//!
//! [`VmStatus::Ready`] means initialized or reset and not yet executed.
//! [`VmStatus::Suspended`] means a successful non-terminal instruction executed
//! or a host call returned backpressure, and execution can continue.
//! [`VmStatus::Halted`] means `Halt` completed successfully.
//! [`VmStatus::Faulted`] means an execution error occurred. Halted and faulted
//! VMs cannot execute further until reset.
//!
//! # Errors and atomicity
//!
//! Initialization failures use [`VmInitError`]; execution failures use
//! [`VmError`]. A failing instruction preserves the program counter, operand
//! stack, and locals, then marks the VM faulted. Checks occur before mutation,
//! so instruction atomicity does not require cloning execution state.
//! Structural bytecode validity guarantees in-bounds references, but runtime
//! stack depth, local initialization, and condition types remain execution-time
//! concerns. Host failures and invalid host results preserve the VM's
//! instruction-level state, but VM instruction atomicity does not roll back
//! externally observable host side effects.
//!
//! # Host calls
//!
//! [`Host`] receives a numeric [`HostFunctionId`], arguments in declared order
//! borrowed from the operand stack, and a preallocated result slice. The VM
//! performs no name-based lookup. Reusable result storage is reserved during
//! construction from the maximum declared return count and validated against
//! the configured stack limit before allocation; arguments are passed without a
//! temporary vector. External hosts are arbitrary user code and are not
//! guaranteed to be allocation-free or hard real-time safe.
//!
//! # Reset
//!
//! [`VirtualMachine::reset`] restores the program counter, stack, locals, and
//! status while preserving the loaded program, configuration, and allocated
//! vector capacities. It does not allocate or reconstruct the VM.
//!
//! # Streaming compatibility
//!
//! Bounded calls and preserved execution context are the mechanisms a future
//! runtime can use to interleave VM execution with downstream capacity, using
//! host backpressure to stop at an uncommitted call. This crate does not
//! implement a host registry or linker, streaming operation production,
//! downstream queues, or integration with a planner or motion kernel.
//!
//! After successful initialization, normal instruction execution and reset do
//! not allocate because stack and local capacities are reserved up front. This
//! allocation behavior does not imply hard real-time or wall-clock deadline
//! guarantees.
//!
//! # Example
//!
//! ```
//! use std::sync::Arc;
//!
//! use boundless_bytecode::{Instruction, Program, Value};
//! use boundless_vm::{StopReason, VirtualMachine, VmConfig, VmStatus};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut builder = Program::builder();
//! let constant = builder.add_constant(Value::Integer(50))?;
//! builder.declare_local()?;
//! builder.declare_local()?;
//! builder.push(Instruction::PushConstant(constant))?;
//! builder.push(Instruction::StoreLocal(0))?;
//! builder.push(Instruction::LoadLocal(0))?;
//! builder.push(Instruction::StoreLocal(1))?;
//! builder.push(Instruction::Halt)?;
//!
//! let program = Arc::new(builder.build()?);
//! let mut vm = VirtualMachine::new(program, VmConfig::default())?;
//!
//! let first = vm.run(2)?;
//! assert_eq!(first.executed_instructions, 2);
//! assert_eq!(first.reason, StopReason::BudgetExhausted);
//! assert_eq!(vm.program_counter(), 2);
//! assert_eq!(vm.locals()[0], Some(Value::Integer(50)));
//!
//! let second = vm.run(1)?;
//! assert_eq!(second.executed_instructions, 1);
//! assert_eq!(vm.stack(), &[Value::Integer(50)]);
//!
//! let third = vm.run(100)?;
//! assert_eq!(third.reason, StopReason::Halted);
//! assert_eq!(vm.status(), VmStatus::Halted);
//! assert_eq!(
//!     vm.locals(),
//!     &[Some(Value::Integer(50)), Some(Value::Integer(50))]
//! );
//! # Ok(())
//! # }
//! ```
#![forbid(unsafe_code)]

mod config;
mod error;
mod execution;
mod host;
mod state;
mod vm;

pub use config::VmConfig;
pub use error::{ValueKind, VmError, VmInitError, VmResource};
pub use execution::{RunOutcome, StepOutcome, StopReason};
pub use host::{Host, HostError, HostFunctionId, HostOutcome};
pub use state::VmStatus;
pub use vm::VirtualMachine;
