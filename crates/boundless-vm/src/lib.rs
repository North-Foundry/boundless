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
//! # Host registration and linking
//!
//! Applications that prefer symbolic host linking can use [`HostRegistry`]
//! instead of implementing [`Host`] manually. A registry is an independent,
//! empty-by-default value parameterized by the application's mutable context
//! type `C`. It has no predefined or privileged functions, no CNC or machine
//! concepts, and no global state. [`HostRegistry::register`] associates an
//! arbitrary non-empty symbolic name, an immutable
//! [`HostFunctionSignature`](boundless_bytecode::HostFunctionSignature), and a
//! [`HostHandler<C>`]. Empty names and duplicate names are rejected without
//! changing the registry.
//!
//! Handlers are plain non-capturing function pointers of type
//! [`HostHandler<C>`]: mutable application state must live in `C`, which all
//! functions in one registry share. Handler code is trusted application code;
//! it may allocate, block, or panic, and the registry makes no real-time or
//! automatic rollback guarantee.
//!
//! [`HostRegistry::link`] resolves every symbolic import in an immutable
//! [`Arc<Program>`](std::sync::Arc) by name and validates its parameter and
//! return types exactly, including count, type, and order, with no implicit
//! conversions. It allocates one handler vector in program import order and
//! invokes no handler. A missing function or signature mismatch returns
//! [`HostLinkError`] before execution. Linking never mutates the registry, and
//! registration order does not affect program-local import indices.
//!
//! The resulting [`LinkedHost`] owns an immutable snapshot of the resolved
//! pointer vector and the exact program allocation. It remains valid after
//! subsequent registry changes or after the registry is dropped. Its
//! [`LinkedHost::virtual_machine`] constructor returns a
//! [`LinkedVirtualMachine`] that wraps a VM using the same program allocation.
//! An already constructed compatible VM can be bound with
//! [`LinkedVirtualMachine::from_virtual_machine`], which verifies program
//! allocation identity once before execution and returns
//! [`HostBindingError::IncompatibleProgram`] otherwise. The safe linked API
//! therefore cannot pair a dispatch table with a different program; no program
//! or import-table comparison occurs per instruction.
//!
//! During linked execution, the wrapper implements [`Host`] internally so the
//! VM continues through its generic host contract. Each call indexes the
//! resolved handler slice with the numeric program-local [`HostFunctionId`],
//! forwards borrowed argument and result slices without copying, and supplies
//! the application context. Execution performs no string comparisons, hashing,
//! map lookup, registration, or heap allocation. Registration and linking are
//! configuration-time operations that may allocate; VM and wrapper construction
//! use the existing VM preallocation rules, and the wrapper adds only one
//! borrowed pointer on the stack (no additional VM heap memory).
//!
//! Host backpressure semantics are unchanged. A handler returning
//! [`HostOutcome::WouldBlock`] must not have committed externally observable
//! effects for that invocation; the VM leaves the call uncommitted, keeps its
//! arguments and program counter unchanged, does not count the instruction, and
//! returns immediately. Neither the registry nor the linked adapter retries
//! automatically, and mutations a handler makes to the application context
//! before returning are not rolled back by the VM. Retry scheduling remains the
//! caller's responsibility.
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
//! host backpressure to stop at an uncommitted call. This crate provides the
//! generic host registry and linker, but does not implement streaming operation
//! production, downstream queues, or integration with a planner or motion
//! kernel.
//!
//! After successful initialization, normal instruction execution and reset do
//! not allocate because stack and local capacities are reserved up front.
//! Linked dispatch adds no allocation to that path. This allocation behavior
//! does not imply hard real-time or wall-clock deadline guarantees; arbitrary
//! handlers remain outside the VM's control.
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
//!
//! # Host registry example
//!
//! ```
//! use std::sync::Arc;
//!
//! use boundless_bytecode::{
//!     HostFunctionSignature, Instruction, Program, Value, ValueType,
//! };
//! use boundless_vm::{HostError, HostOutcome, HostRegistry, StopReason, VmConfig};
//!
//! #[derive(Default)]
//! struct ApplicationContext {
//!     accepted_operations: i64,
//! }
//!
//! fn emit(
//!     context: &mut ApplicationContext,
//!     arguments: &[Value],
//!     results: &mut [Value],
//! ) -> HostOutcome {
//!     let ([Value::Integer(operation)], [result]) = (arguments, results) else {
//!         return HostOutcome::Failed(HostError::new(1));
//!     };
//!     context.accepted_operations += operation;
//!     *result = Value::Integer(context.accepted_operations);
//!     HostOutcome::Completed
//! }
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut builder = Program::builder();
//! let operation = builder.add_constant(Value::Integer(2))?;
//! let signature = HostFunctionSignature::new(
//!     vec![ValueType::Integer],
//!     vec![ValueType::Integer],
//! );
//! let import = builder.add_host_import("application.emit", signature.clone())?;
//! builder.push(Instruction::PushConstant(operation))?;
//! builder.push_host_call(import)?;
//! builder.push(Instruction::Halt)?;
//! let program = Arc::new(builder.build()?);
//!
//! let mut registry = HostRegistry::<ApplicationContext>::new();
//! registry.register("application.emit", signature, emit)?;
//! let linked = registry.link(&program)?;
//! let mut runtime = linked.virtual_machine(VmConfig::default())?;
//! let mut context = ApplicationContext::default();
//! let outcome = runtime.run(100, &mut context)?;
//! assert_eq!(outcome.reason, StopReason::Halted);
//! assert_eq!(context.accepted_operations, 2);
//! assert_eq!(runtime.stack(), &[Value::Integer(2)]);
//! # Ok(())
//! # }
//! ```
#![forbid(unsafe_code)]

mod config;
mod error;
mod execution;
mod host;
mod linked;
mod registry;
mod state;
mod vm;

pub use config::VmConfig;
pub use error::{ValueKind, VmError, VmInitError, VmResource};
pub use execution::{RunOutcome, StepOutcome, StopReason};
pub use host::{Host, HostError, HostFunctionId, HostOutcome};
pub use linked::{HostBindingError, INVALID_DISPATCH_ERROR, LinkedHost, LinkedVirtualMachine};
pub use registry::{HostHandler, HostLinkError, HostRegistrationError, HostRegistry};
pub use state::VmStatus;
pub use vm::VirtualMachine;
