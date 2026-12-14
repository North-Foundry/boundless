use std::sync::Arc;

use boundless_bytecode::{Instruction, Program, Value};

use crate::VmConfig;
use crate::error::{ValueKind, VmError, VmInitError, VmResource};
use crate::execution::{RunOutcome, StepOutcome, StopReason};
use crate::state::VmStatus;

/// A bounded, resumable virtual machine for one immutable bytecode program.
///
/// # Invariants
///
/// The VM preserves these properties across public execution boundaries:
///
/// - The loaded program is immutable and structurally validated.
/// - The program counter addresses an existing instruction.
/// - The operand stack never exceeds `config.max_stack_depth`.
/// - Local storage length equals the program's declared local count and never
///   changes during execution.
/// - Stack and local storage capacities do not grow after initialization and
///   are retained by [`VirtualMachine::reset`].
/// - Halted and faulted VMs cannot advance until reset.
/// - Failing instructions leave the program counter, stack, and locals
///   unchanged; successful instructions commit their effects exactly once.
/// - Bounded execution never exceeds its instruction budget, and a zero budget
///   leaves ready or suspended execution state unchanged.
pub struct VirtualMachine {
    program: Arc<Program>,
    program_counter: usize,
    stack: Vec<Value>,
    locals: Vec<Option<Value>>,
    status: VmStatus,
    config: VmConfig,
}

impl VirtualMachine {
    /**
     * Create a ready VM and reserve all configured execution storage.
     *
     * The program's declared local count is checked before local storage is
     * allocated. Every local is initialized to `None`. Operand-stack storage is
     * reserved according to `config.max_stack_depth` but begins empty.
     *
     * # Errors
     *
     * Returns [`VmInitError::LocalLimitExceeded`] when the program declares more
     * locals than configured, or [`VmInitError::AllocationFailed`] when initial
     * storage cannot be reserved.
     */
    pub fn new(program: Arc<Program>, config: VmConfig) -> Result<Self, VmInitError> {
        let declared_local_count = program.local_count();
        let local_count =
            usize::try_from(declared_local_count).map_err(|_| VmInitError::LocalLimitExceeded {
                local_count: declared_local_count,
                max_locals: config.max_locals,
            })?;
        if local_count > config.max_locals {
            return Err(VmInitError::LocalLimitExceeded {
                local_count: declared_local_count,
                max_locals: config.max_locals,
            });
        }

        let mut locals = Vec::new();
        locals
            .try_reserve_exact(local_count)
            .map_err(|_| VmInitError::AllocationFailed {
                resource: VmResource::Locals,
                requested: local_count,
            })?;
        locals.resize(local_count, None);

        let mut stack = Vec::new();
        stack
            .try_reserve_exact(config.max_stack_depth)
            .map_err(|_| VmInitError::AllocationFailed {
                resource: VmResource::Stack,
                requested: config.max_stack_depth,
            })?;

        Ok(Self {
            program,
            program_counter: 0,
            stack,
            locals,
            status: VmStatus::Ready,
            config,
        })
    }

    /**
     * Execute at most one instruction.
     *
     * A successful non-terminal instruction leaves the VM suspended. Executing
     * `Halt` leaves the program counter on the halt instruction and marks the VM
     * halted. Calling this method on a halted VM returns
     * [`StepOutcome::Halted`] without modifying state. Calling it on a faulted
     * VM returns [`VmError::InvalidExecutionState`] without modifying state.
     */
    pub fn step(&mut self) -> Result<StepOutcome, VmError> {
        match self.status {
            VmStatus::Halted => return Ok(StepOutcome::Halted),
            VmStatus::Faulted => {
                return Err(VmError::InvalidExecutionState {
                    status: self.status,
                });
            }
            VmStatus::Ready | VmStatus::Suspended => {}
        }

        match self.execute_current_instruction() {
            Ok(outcome) => {
                self.status = match outcome {
                    StepOutcome::Advanced => VmStatus::Suspended,
                    StepOutcome::Halted => VmStatus::Halted,
                };
                Ok(outcome)
            }
            Err(error) => {
                self.status = VmStatus::Faulted;
                Err(error)
            }
        }
    }

    /**
     * Execute no more than the supplied instruction budget.
     *
     * The budget bounds instruction count, not elapsed wall-clock time. `Halt`
     * counts as one instruction when first executed. Execution stops
     * immediately after the budget is consumed, after `Halt` executes, or after
     * an error. A halted VM returns
     * [`StopReason::Halted`] with zero executed instructions. A faulted VM
     * returns [`VmError::InvalidExecutionState`]. A zero budget leaves ready or
     * suspended execution state unchanged.
     */
    pub fn run(&mut self, instruction_budget: usize) -> Result<RunOutcome, VmError> {
        match self.status {
            VmStatus::Halted => {
                return Ok(RunOutcome {
                    executed_instructions: 0,
                    reason: StopReason::Halted,
                });
            }
            VmStatus::Faulted => {
                return Err(VmError::InvalidExecutionState {
                    status: self.status,
                });
            }
            VmStatus::Ready | VmStatus::Suspended => {}
        }

        let mut executed_instructions = 0;
        while executed_instructions < instruction_budget {
            match self.execute_current_instruction() {
                Ok(StepOutcome::Advanced) => executed_instructions += 1,
                Ok(StepOutcome::Halted) => {
                    executed_instructions += 1;
                    self.status = VmStatus::Halted;
                    return Ok(RunOutcome {
                        executed_instructions,
                        reason: StopReason::Halted,
                    });
                }
                Err(error) => {
                    self.status = VmStatus::Faulted;
                    return Err(error);
                }
            }
        }

        if executed_instructions > 0 {
            self.status = VmStatus::Suspended;
        }
        Ok(RunOutcome {
            executed_instructions,
            reason: StopReason::BudgetExhausted,
        })
    }

    /**
     * Reset execution state while preserving the program, configuration, and
     * allocated capacities.
     */
    pub fn reset(&mut self) {
        self.program_counter = 0;
        self.stack.clear();
        self.locals.fill(None);
        self.status = VmStatus::Ready;
    }

    /**
     * Return the current execution status.
     */
    pub fn status(&self) -> VmStatus {
        self.status
    }

    /**
     * Return the index of the next instruction to execute.
     *
     * After successful termination, the program counter points at `Halt`. After
     * a fault, it points at the instruction that failed.
     */
    pub fn program_counter(&self) -> usize {
        self.program_counter
    }

    /**
     * Borrow the operand stack from bottom to top.
     */
    pub fn stack(&self) -> &[Value] {
        &self.stack
    }

    /**
     * Borrow every local slot, including uninitialized slots.
     */
    pub fn locals(&self) -> &[Option<Value>] {
        &self.locals
    }

    /**
     * Borrow the immutable program shared by this VM.
     */
    pub fn program(&self) -> &Program {
        self.program.as_ref()
    }

    /**
     * Borrow this VM's configured resource limits.
     */
    pub fn config(&self) -> &VmConfig {
        &self.config
    }

    /**
     * Execute the instruction addressed by the current program counter.
     */
    // `run` invokes this for every instruction. Without inlining, release
    // builds emit a function call and callee-save frame per instruction; the
    // single implementation is kept inline at the two public entry points.
    #[inline(always)]
    fn execute_current_instruction(&mut self) -> Result<StepOutcome, VmError> {
        let Some(instruction) = self
            .program
            .instructions()
            .get(self.program_counter)
            .copied()
        else {
            return Err(VmError::InvalidProgramCounter {
                program_counter: self.program_counter,
                instruction_count: self.program.instructions().len(),
            });
        };

        match instruction {
            Instruction::Nop => {
                let next = next_program_counter(self.program_counter, self.program.as_ref())?;
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::PushConstant(constant_index) => {
                if self.stack.len() >= self.config.max_stack_depth {
                    return Err(VmError::StackOverflow {
                        program_counter: self.program_counter,
                        max_stack_depth: self.config.max_stack_depth,
                    });
                }
                let Some(value) = usize::try_from(constant_index)
                    .ok()
                    .and_then(|index| self.program.constants().get(index))
                    .copied()
                else {
                    return Err(VmError::InvalidConstantReference {
                        program_counter: self.program_counter,
                        constant_index,
                        constant_count: self.program.constants().len(),
                    });
                };
                let next = next_program_counter(self.program_counter, self.program.as_ref())?;
                self.stack.push(value);
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::LoadLocal(local_index) => {
                let Some(local) = usize::try_from(local_index)
                    .ok()
                    .and_then(|index| self.locals.get(index))
                else {
                    return Err(VmError::InvalidLocalReference {
                        program_counter: self.program_counter,
                        local_index,
                        local_count: self.locals.len(),
                    });
                };
                let Some(value) = *local else {
                    return Err(VmError::UninitializedLocal {
                        program_counter: self.program_counter,
                        local_index,
                    });
                };
                if self.stack.len() >= self.config.max_stack_depth {
                    return Err(VmError::StackOverflow {
                        program_counter: self.program_counter,
                        max_stack_depth: self.config.max_stack_depth,
                    });
                }
                let next = next_program_counter(self.program_counter, self.program.as_ref())?;
                self.stack.push(value);
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::StoreLocal(local_index) => {
                // Underflow takes precedence over local-reference validation.
                // The later checked `pop` prevents panic paths; the optimizer
                // may merge these length checks in release builds.
                if self.stack.is_empty() {
                    return Err(VmError::StackUnderflow {
                        program_counter: self.program_counter,
                    });
                }
                let Some(local) = usize::try_from(local_index)
                    .ok()
                    .and_then(|index| self.locals.get_mut(index))
                else {
                    return Err(VmError::InvalidLocalReference {
                        program_counter: self.program_counter,
                        local_index,
                        local_count: self.locals.len(),
                    });
                };
                let next = next_program_counter(self.program_counter, self.program.as_ref())?;
                let Some(value) = self.stack.pop() else {
                    return Err(VmError::StackUnderflow {
                        program_counter: self.program_counter,
                    });
                };
                *local = Some(value);
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::Jump(target_index) => {
                self.program_counter = self.jump_target(target_index)?;
                Ok(StepOutcome::Advanced)
            }
            Instruction::JumpIfFalse(target_index) => {
                let Some(value) = self.stack.last().copied() else {
                    return Err(VmError::StackUnderflow {
                        program_counter: self.program_counter,
                    });
                };
                let condition = match value {
                    Value::Bool(condition) => condition,
                    other => {
                        return Err(VmError::InvalidConditionType {
                            program_counter: self.program_counter,
                            actual: value_kind(other),
                        });
                    }
                };
                let next = if condition {
                    next_program_counter(self.program_counter, self.program.as_ref())?
                } else {
                    self.jump_target(target_index)?
                };
                let _ = self.stack.pop();
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::Halt => Ok(StepOutcome::Halted),
        }
    }

    /**
     * Resolve an absolute jump target against the instruction sequence.
     */
    fn jump_target(&self, target_index: u32) -> Result<usize, VmError> {
        let instruction_count = self.program.instructions().len();
        usize::try_from(target_index)
            .ok()
            .filter(|index| *index < instruction_count)
            .ok_or(VmError::InvalidJumpTarget {
                program_counter: self.program_counter,
                target_index,
                instruction_count,
            })
    }
}

/**
 * Advance a program counter, constructing overflow metadata only on failure.
 */
fn next_program_counter(program_counter: usize, program: &Program) -> Result<usize, VmError> {
    program_counter
        .checked_add(1)
        .ok_or_else(|| VmError::InvalidProgramCounter {
            program_counter,
            instruction_count: program.instructions().len(),
        })
}

/**
 * Return the runtime category of a value.
 */
fn value_kind(value: Value) -> ValueKind {
    match value {
        Value::Bool(_) => ValueKind::Bool,
        Value::Integer(_) => ValueKind::Integer,
        Value::Float(_) => ValueKind::Float,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use boundless_bytecode::{Instruction, Value};

    /**
     * Verifies execution and reset retain preallocated vector capacities.
     */
    #[test]
    fn reset_preserves_allocated_capacities() {
        let program = Arc::new(
            Program::new(
                vec![
                    Instruction::PushConstant(0),
                    Instruction::StoreLocal(0),
                    Instruction::PushConstant(0),
                    Instruction::Halt,
                ],
                vec![Value::Integer(1)],
                4,
            )
            .unwrap(),
        );
        let config = VmConfig {
            max_stack_depth: 8,
            max_locals: 4,
        };
        let mut vm = VirtualMachine::new(program, config).unwrap();
        let stack_capacity = vm.stack.capacity();
        let locals_capacity = vm.locals.capacity();

        assert!(stack_capacity >= 8);
        assert!(locals_capacity >= 4);

        for _ in 0..64 {
            vm.reset();
            assert_eq!(vm.stack.capacity(), stack_capacity);
            assert_eq!(vm.locals.capacity(), locals_capacity);

            vm.run(3).unwrap();
            assert_eq!(vm.stack(), &[Value::Integer(1)]);
            assert_eq!(vm.locals()[0], Some(Value::Integer(1)));
            assert_eq!(vm.stack.capacity(), stack_capacity);
            assert_eq!(vm.locals.capacity(), locals_capacity);
        }

        vm.reset();
        assert_eq!(vm.stack.capacity(), stack_capacity);
        assert_eq!(vm.locals.capacity(), locals_capacity);
    }
}
