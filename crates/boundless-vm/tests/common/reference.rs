use boundless_bytecode::{Instruction, Program, Value};
use boundless_vm::{RunOutcome, StepOutcome, StopReason, ValueKind, VmConfig, VmError, VmStatus};

/**
 * Independent, deliberately simple reference interpreter for test comparisons.
 */
pub struct ReferenceMachine<'program> {
    program: &'program Program,
    config: VmConfig,
    program_counter: usize,
    stack: Vec<Value>,
    locals: Vec<Option<Value>>,
    status: VmStatus,
}

impl<'program> ReferenceMachine<'program> {
    /**
     * Create a ready reference machine with independent execution storage.
     */
    pub fn new(program: &'program Program, config: VmConfig) -> Self {
        let local_count = usize::try_from(program.local_count()).expect("locals fit usize");
        assert!(local_count <= config.max_locals);
        Self {
            program,
            config,
            program_counter: 0,
            stack: Vec::new(),
            locals: vec![None; local_count],
            status: VmStatus::Ready,
        }
    }

    /**
     * Reset execution state while preserving the program and configuration.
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
     * Return the next instruction index.
     */
    pub fn program_counter(&self) -> usize {
        self.program_counter
    }

    /**
     * Borrow the operand stack.
     */
    pub fn stack(&self) -> &[Value] {
        &self.stack
    }

    /**
     * Borrow local storage.
     */
    pub fn locals(&self) -> &[Option<Value>] {
        &self.locals
    }

    /**
     * Execute one instruction using a straightforward match implementation.
     */
    pub fn step(&mut self) -> Result<StepOutcome, VmError> {
        match self.status {
            VmStatus::Halted => return Ok(StepOutcome::Halted),
            VmStatus::Faulted => {
                return Err(VmError::InvalidExecutionState {
                    status: VmStatus::Faulted,
                });
            }
            VmStatus::Ready | VmStatus::Suspended => {}
        }

        match self.execute_instruction() {
            Ok(StepOutcome::Advanced) => {
                self.status = VmStatus::Suspended;
                Ok(StepOutcome::Advanced)
            }
            Ok(StepOutcome::HostWouldBlock) => {
                self.status = VmStatus::Suspended;
                Ok(StepOutcome::HostWouldBlock)
            }
            Ok(StepOutcome::Halted) => {
                self.status = VmStatus::Halted;
                Ok(StepOutcome::Halted)
            }
            Err(error) => {
                self.status = VmStatus::Faulted;
                Err(error)
            }
        }
    }

    /**
     * Execute a bounded sequence of instructions through the reference step.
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
                    status: VmStatus::Faulted,
                });
            }
            VmStatus::Ready | VmStatus::Suspended => {}
        }

        let mut executed_instructions = 0;
        while executed_instructions < instruction_budget {
            match self.step()? {
                StepOutcome::Advanced => executed_instructions += 1,
                StepOutcome::Halted => {
                    executed_instructions += 1;
                    return Ok(RunOutcome {
                        executed_instructions,
                        reason: StopReason::Halted,
                    });
                }
                StepOutcome::HostWouldBlock => {
                    self.status = VmStatus::Suspended;
                    return Ok(RunOutcome {
                        executed_instructions,
                        reason: StopReason::HostWouldBlock,
                    });
                }
            }
        }
        Ok(RunOutcome {
            executed_instructions,
            reason: StopReason::BudgetExhausted,
        })
    }

    /**
     * Execute the current instruction without modifying status.
     */
    fn execute_instruction(&mut self) -> Result<StepOutcome, VmError> {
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
                self.program_counter = next_program_counter(self.program_counter, self.program)?;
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
                let next = next_program_counter(self.program_counter, self.program)?;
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
                let next = next_program_counter(self.program_counter, self.program)?;
                self.stack.push(value);
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::StoreLocal(local_index) => {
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
                let next = next_program_counter(self.program_counter, self.program)?;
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
                self.program_counter =
                    jump_target(self.program_counter, target_index, self.program)?;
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
                            actual: reference_value_kind(other),
                        });
                    }
                };
                let next = if condition {
                    next_program_counter(self.program_counter, self.program)?
                } else {
                    jump_target(self.program_counter, target_index, self.program)?
                };
                let _ = self.stack.pop();
                self.program_counter = next;
                Ok(StepOutcome::Advanced)
            }
            Instruction::CallHost(function_index) => Err(VmError::MissingHost {
                program_counter: self.program_counter,
                function_index,
            }),
            Instruction::Halt => Ok(StepOutcome::Halted),
        }
    }
}

/**
 * Compute the next sequential program counter for the reference interpreter.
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
 * Resolve an absolute jump target for the reference interpreter.
 */
fn jump_target(
    program_counter: usize,
    target_index: u32,
    program: &Program,
) -> Result<usize, VmError> {
    let instruction_count = program.instructions().len();
    usize::try_from(target_index)
        .ok()
        .filter(|index| *index < instruction_count)
        .ok_or(VmError::InvalidJumpTarget {
            program_counter,
            target_index,
            instruction_count,
        })
}

/**
 * Return the type category of a value for condition errors.
 */
fn reference_value_kind(value: Value) -> ValueKind {
    match value {
        Value::Bool(_) => ValueKind::Bool,
        Value::Integer(_) => ValueKind::Integer,
        Value::Float(_) => ValueKind::Float,
    }
}
