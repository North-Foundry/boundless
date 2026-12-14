mod common;

use std::sync::Arc;

use boundless_bytecode::{Instruction, Program, Value};
use boundless_vm::{
    RunOutcome, StopReason, ValueKind, VirtualMachine, VmConfig, VmError, VmStatus,
};
use common::reference::ReferenceMachine;
use common::snapshot::{snapshot_locals, snapshot_values};

const GENERATED_SEEDS: u64 = 512;
const MAX_STEP_BOUNDARIES: usize = 64;
const MAX_RUN_CALLS: usize = 32;
const FLOAT_PATTERN_BITS: [u64; 12] = [
    0x0000_0000_0000_0000,
    0x8000_0000_0000_0000,
    0x7ff0_0000_0000_0000,
    0xfff0_0000_0000_0000,
    0x0000_0000_0000_0001,
    0x7fef_ffff_ffff_ffff,
    0xffef_ffff_ffff_ffff,
    0x7ff8_0000_0000_0001,
    0x7ff8_0000_0000_1234,
    0x3ff4_0000_0000_0000,
    0xbff2_0000_0000_0000,
    0x3fb9_9999_9999_999a,
];

/**
 * Small deterministic generator used only by differential tests.
 */
struct DeterministicRng {
    state: u64,
}

impl DeterministicRng {
    /**
     * Initialize the generator from a fixed seed.
     */
    fn new(seed: u64) -> Self {
        Self {
            state: seed ^ 0x9e37_79b9_7f4a_7c15,
        }
    }

    /**
     * Return the next deterministic pseudo-random word.
     */
    fn next_u64(&mut self) -> u64 {
        self.state = self
            .state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        self.state
    }

    /**
     * Return a deterministic value strictly below the supplied bound.
     */
    fn below(&mut self, upper: usize) -> usize {
        assert!(upper > 0);
        let upper_u64 = u64::try_from(upper).expect("test bound fits u64");
        usize::try_from(self.next_u64() % upper_u64).expect("remainder fits usize")
    }
}

/**
 * Coverage accumulated while executing generated programs and feature seeds.
 */
#[derive(Default)]
struct Coverage {
    instructions: [bool; 7],
    forward_jumps: bool,
    backward_jumps: bool,
    self_jumps: bool,
    bool_true_conditions: bool,
    bool_false_conditions: bool,
    integer_condition_errors: bool,
    float_condition_errors: bool,
    initialized_local_loads: bool,
    uninitialized_local_loads: bool,
    empty_stack_stores: bool,
    nonempty_stack_stores: bool,
    full_stack_pushes: bool,
    nonfull_stack_pushes: bool,
    underflow_errors: bool,
    overflow_errors: bool,
    uninitialized_local_errors: bool,
    halted: bool,
    suspended: bool,
    faulted: bool,
    budget_exhausted: bool,
    early_halts: bool,
}

impl Coverage {
    /**
     * Inspect the instruction about to execute in the reference machine.
     */
    fn observe_before_step(
        &mut self,
        program: &Program,
        reference: &ReferenceMachine<'_>,
        config: VmConfig,
    ) {
        let program_counter = reference.program_counter();
        let Some(instruction) = program.instructions().get(program_counter).copied() else {
            return;
        };
        if let Some(slot) = instruction_slot(instruction) {
            self.instructions[slot] = true;
        }
        match instruction {
            Instruction::PushConstant(_) => {
                if reference.stack().len() >= config.max_stack_depth {
                    self.full_stack_pushes = true;
                } else {
                    self.nonfull_stack_pushes = true;
                }
            }
            Instruction::LoadLocal(index) => {
                let local = usize::try_from(index)
                    .ok()
                    .and_then(|index| reference.locals().get(index).copied().flatten());
                if local.is_some() {
                    self.initialized_local_loads = true;
                } else {
                    self.uninitialized_local_loads = true;
                }
            }
            Instruction::StoreLocal(_) => {
                if reference.stack().is_empty() {
                    self.empty_stack_stores = true;
                } else {
                    self.nonempty_stack_stores = true;
                }
            }
            Instruction::Jump(target) => {
                self.observe_jump(program_counter, target);
            }
            Instruction::JumpIfFalse(target) => {
                self.observe_jump(program_counter, target);
                match reference.stack().last().copied() {
                    Some(Value::Bool(true)) => self.bool_true_conditions = true,
                    Some(Value::Bool(false)) => self.bool_false_conditions = true,
                    Some(Value::Integer(_)) => self.integer_condition_errors = true,
                    Some(Value::Float(_)) => self.float_condition_errors = true,
                    None => {}
                }
            }
            Instruction::Nop => {}
            Instruction::CallHost(_) => {}
            Instruction::Halt => {
                if program_counter + 1 < program.instructions().len() {
                    self.early_halts = true;
                }
            }
        }
    }

    /**
     * Record whether a jump moves forward, backward, or to itself.
     */
    fn observe_jump(&mut self, program_counter: usize, target: u32) {
        let target = usize::try_from(target).expect("generated target fits usize");
        if target > program_counter {
            self.forward_jumps = true;
        } else if target < program_counter {
            self.backward_jumps = true;
        } else {
            self.self_jumps = true;
        }
    }

    /**
     * Record an execution error and resulting VM status.
     */
    fn observe_error(&mut self, error: &VmError) {
        match error {
            VmError::StackUnderflow { .. } => self.underflow_errors = true,
            VmError::StackOverflow { .. } => self.overflow_errors = true,
            VmError::UninitializedLocal { .. } => self.uninitialized_local_errors = true,
            VmError::InvalidConditionType {
                actual: ValueKind::Integer,
                ..
            } => self.integer_condition_errors = true,
            VmError::InvalidConditionType {
                actual: ValueKind::Float,
                ..
            } => self.float_condition_errors = true,
            _ => {}
        }
        self.faulted = true;
    }

    /**
     * Record externally observable status and halt material.
     */
    fn observe_status(&mut self, status: VmStatus) {
        match status {
            VmStatus::Suspended => self.suspended = true,
            VmStatus::Halted => self.halted = true,
            VmStatus::Faulted => self.faulted = true,
            VmStatus::Ready => {}
        }
    }

    /**
     * Assert that generated workloads exercised every required feature.
     */
    fn assert_complete(&self) {
        assert!(self.instructions.iter().all(|seen| *seen));
        assert!(self.forward_jumps);
        assert!(self.backward_jumps);
        assert!(self.self_jumps);
        assert!(self.bool_true_conditions);
        assert!(self.bool_false_conditions);
        assert!(self.integer_condition_errors);
        assert!(self.float_condition_errors);
        assert!(self.initialized_local_loads);
        assert!(self.uninitialized_local_loads);
        assert!(self.empty_stack_stores);
        assert!(self.nonempty_stack_stores);
        assert!(self.full_stack_pushes);
        assert!(self.nonfull_stack_pushes);
        assert!(self.underflow_errors);
        assert!(self.overflow_errors);
        assert!(self.uninitialized_local_errors);
        assert!(self.halted);
        assert!(self.suspended);
        assert!(self.faulted);
        assert!(self.budget_exhausted);
        assert!(self.early_halts);
    }
}

/**
 * Compare production and reference execution state using exact float bits.
 */
fn assert_same_state(
    production: &VirtualMachine,
    reference: &ReferenceMachine<'_>,
    seed: u64,
    program: &Program,
    context: &str,
) {
    assert_eq!(
        production.program_counter(),
        reference.program_counter(),
        "seed {seed} {context}: program counter; program {program:?}"
    );
    assert_eq!(
        production.status(),
        reference.status(),
        "seed {seed} {context}: status; program {program:?}"
    );
    assert_eq!(
        snapshot_values(production.stack()),
        snapshot_values(reference.stack()),
        "seed {seed} {context}: operand stack; program {program:?}"
    );
    assert_eq!(
        snapshot_locals(production.locals()),
        snapshot_locals(reference.locals()),
        "seed {seed} {context}: locals; program {program:?}"
    );
}

/**
 * Return a stable instruction slot for coverage tracking.
 */
fn instruction_slot(instruction: Instruction) -> Option<usize> {
    match instruction {
        Instruction::Nop => Some(0),
        Instruction::PushConstant(_) => Some(1),
        Instruction::LoadLocal(_) => Some(2),
        Instruction::StoreLocal(_) => Some(3),
        Instruction::Jump(_) => Some(4),
        Instruction::JumpIfFalse(_) => Some(5),
        Instruction::CallHost(_) => None,
        Instruction::Halt => Some(6),
    }
}

/**
 * Verify generated programs match the independent reference interpreter.
 */
#[test]
fn generated_programs_match_reference_interpreter() {
    let mut coverage = Coverage::default();
    for seed in 0..GENERATED_SEEDS {
        let (program, config) = generate_program(seed);
        let program = Arc::new(program);
        let mut production = VirtualMachine::new(Arc::clone(&program), config).unwrap();
        let mut reference = ReferenceMachine::new(program.as_ref(), config);

        for boundary in 0..MAX_STEP_BOUNDARIES {
            if !matches!(reference.status(), VmStatus::Ready | VmStatus::Suspended) {
                break;
            }
            coverage.observe_before_step(program.as_ref(), &reference, config);
            let production_result = production.step();
            let reference_result = reference.step();
            assert_eq!(
                production_result, reference_result,
                "seed {seed} step boundary {boundary}; program {program:?}"
            );
            if let Err(error) = &production_result {
                coverage.observe_error(error);
            }
            coverage.observe_status(reference.status());
            assert_same_state(
                &production,
                &reference,
                seed,
                program.as_ref(),
                &format!("step boundary {boundary}"),
            );
        }

        if seed % 8 == 0 {
            production.reset();
            reference.reset();
            assert_same_state(
                &production,
                &reference,
                seed,
                program.as_ref(),
                "after reset",
            );
        }

        let mut production = VirtualMachine::new(Arc::clone(&program), config).unwrap();
        let mut reference = ReferenceMachine::new(program.as_ref(), config);
        let budgets = [0, 1, 2, 3, 5, 8, 13];
        let offset = usize::try_from(seed % 7).expect("seed offset fits usize");
        for call_index in 0..MAX_RUN_CALLS {
            if matches!(reference.status(), VmStatus::Halted | VmStatus::Faulted) {
                break;
            }
            let budget = budgets[(offset + call_index) % budgets.len()];
            let production_result = production.run(budget);
            let reference_result = reference.run(budget);
            assert_eq!(
                production_result, reference_result,
                "seed {seed} run call {call_index} budget {budget}; program {program:?}"
            );
            match &production_result {
                Ok(RunOutcome { reason, .. }) => {
                    if *reason == StopReason::Halted {
                        coverage.halted = true;
                    } else {
                        coverage.budget_exhausted = true;
                    }
                }
                Err(error) => coverage.observe_error(error),
            }
            coverage.observe_status(reference.status());
            assert_same_state(
                &production,
                &reference,
                seed,
                program.as_ref(),
                &format!("run call {call_index} budget {budget}"),
            );
            if production_result.is_err() {
                break;
            }
        }
    }
    coverage.assert_complete();
}

/**
 * Build a deterministic program and configuration for a seed.
 */
fn generate_program(seed: u64) -> (Program, VmConfig) {
    match seed % 16 {
        0 => initialized_local_program(),
        1 => uninitialized_local_program(),
        2 => full_stack_program(seed),
        3 => empty_stack_program(),
        4 => invalid_condition_program(Value::Integer(42)),
        5 => invalid_condition_program(Value::Float(f64::from_bits(
            FLOAT_PATTERN_BITS[usize::try_from(seed % 12).expect("pattern index fits")],
        ))),
        6 => valid_true_condition_program(),
        7 => valid_false_condition_program(),
        8 => backward_jump_program(),
        9 => self_jump_program(),
        10 => forward_jump_program(),
        _ => random_program(seed),
    }
}

/**
 * Build a program that loads an initialized local.
 */
fn initialized_local_program() -> (Program, VmConfig) {
    (
        Program::new(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::LoadLocal(0),
                Instruction::Nop,
                Instruction::Halt,
            ],
            vec![Value::Integer(42)],
            1,
        )
        .unwrap(),
        VmConfig {
            max_stack_depth: 2,
            max_locals: 1,
        },
    )
}

/**
 * Build a program that loads an uninitialized local.
 */
fn uninitialized_local_program() -> (Program, VmConfig) {
    (
        Program::new(
            vec![Instruction::LoadLocal(0), Instruction::Halt],
            Vec::new(),
            1,
        )
        .unwrap(),
        VmConfig {
            max_stack_depth: 1,
            max_locals: 1,
        },
    )
}

/**
 * Build a program that attempts to push past a full stack.
 */
fn full_stack_program(seed: u64) -> (Program, VmConfig) {
    let bits = FLOAT_PATTERN_BITS[usize::try_from(seed % 12).expect("pattern index fits")];
    (
        Program::new(
            vec![
                Instruction::PushConstant(0),
                Instruction::PushConstant(0),
                Instruction::Halt,
            ],
            vec![Value::Float(f64::from_bits(bits))],
            0,
        )
        .unwrap(),
        VmConfig {
            max_stack_depth: 1,
            max_locals: 0,
        },
    )
}

/**
 * Build a program that stores from an empty stack.
 */
fn empty_stack_program() -> (Program, VmConfig) {
    (
        Program::new(
            vec![Instruction::StoreLocal(0), Instruction::Halt],
            Vec::new(),
            1,
        )
        .unwrap(),
        VmConfig {
            max_stack_depth: 1,
            max_locals: 1,
        },
    )
}

/**
 * Build a program whose conditional jump receives a numeric condition.
 */
fn invalid_condition_program(condition: Value) -> (Program, VmConfig) {
    (
        Program::new(
            vec![
                Instruction::PushConstant(0),
                Instruction::JumpIfFalse(2),
                Instruction::Halt,
            ],
            vec![condition],
            0,
        )
        .unwrap(),
        VmConfig {
            max_stack_depth: 2,
            max_locals: 0,
        },
    )
}

/**
 * Build a program that takes no conditional branch on a true condition.
 */
fn valid_true_condition_program() -> (Program, VmConfig) {
    (
        Program::new(
            vec![
                Instruction::PushConstant(0),
                Instruction::JumpIfFalse(2),
                Instruction::Halt,
            ],
            vec![Value::Bool(true)],
            0,
        )
        .unwrap(),
        VmConfig {
            max_stack_depth: 2,
            max_locals: 0,
        },
    )
}

/**
 * Build a program taking a false conditional branch to an early halt.
 */
fn valid_false_condition_program() -> (Program, VmConfig) {
    (
        Program::new(
            vec![
                Instruction::PushConstant(0),
                Instruction::JumpIfFalse(2),
                Instruction::Nop,
                Instruction::Halt,
                Instruction::Nop,
                Instruction::Halt,
            ],
            vec![Value::Bool(false)],
            0,
        )
        .unwrap(),
        VmConfig {
            max_stack_depth: 2,
            max_locals: 0,
        },
    )
}

/**
 * Build a deterministic backward-jump program.
 */
fn backward_jump_program() -> (Program, VmConfig) {
    (
        Program::new(
            vec![Instruction::Nop, Instruction::Jump(0), Instruction::Halt],
            Vec::new(),
            0,
        )
        .unwrap(),
        VmConfig {
            max_stack_depth: 1,
            max_locals: 0,
        },
    )
}

/**
 * Build a deterministic self-jump program.
 */
fn self_jump_program() -> (Program, VmConfig) {
    (
        Program::new(vec![Instruction::Jump(0), Instruction::Halt], Vec::new(), 0).unwrap(),
        VmConfig {
            max_stack_depth: 1,
            max_locals: 0,
        },
    )
}

/**
 * Build a deterministic forward-jump program.
 */
fn forward_jump_program() -> (Program, VmConfig) {
    (
        Program::new(
            vec![Instruction::Jump(2), Instruction::Nop, Instruction::Halt],
            Vec::new(),
            0,
        )
        .unwrap(),
        VmConfig {
            max_stack_depth: 1,
            max_locals: 0,
        },
    )
}

/**
 * Build a random structurally valid program using the public bytecode API.
 */
fn random_program(seed: u64) -> (Program, VmConfig) {
    let mut rng = DeterministicRng::new(seed);
    let constant_count = rng.below(5);
    let mut constants = Vec::with_capacity(constant_count);
    for _ in 0..constant_count {
        let value = match rng.below(4) {
            0 => Value::Bool(rng.below(2) == 0),
            1 => Value::Integer(i64::try_from(rng.below(17)).expect("integer fits i64") - 8),
            _ => Value::Float(f64::from_bits(
                FLOAT_PATTERN_BITS[rng.below(FLOAT_PATTERN_BITS.len())],
            )),
        };
        constants.push(value);
    }

    let local_count = u32::try_from(rng.below(4)).expect("local count fits u32");
    let max_stack_depth = rng.below(4);
    let max_locals = usize::try_from(local_count).expect("local count fits usize");
    let instruction_count = 2 + rng.below(12);
    let mut instructions = Vec::with_capacity(instruction_count);
    for index in 0..instruction_count - 1 {
        let instruction = match rng.below(12) {
            0 | 1 | 10 => Instruction::Nop,
            2 | 3 if !constants.is_empty() => Instruction::PushConstant(
                u32::try_from(rng.below(constants.len())).expect("constant index fits u32"),
            ),
            4 if local_count > 0 => Instruction::LoadLocal(
                u32::try_from(rng.below(max_locals)).expect("local index fits u32"),
            ),
            5 | 6 if local_count > 0 => Instruction::StoreLocal(
                u32::try_from(rng.below(max_locals)).expect("local index fits u32"),
            ),
            7 => Instruction::Jump(generate_jump_target(&mut rng, index, instruction_count)),
            8 | 9 => {
                Instruction::JumpIfFalse(generate_jump_target(&mut rng, index, instruction_count))
            }
            11 => Instruction::Halt,
            _ => Instruction::Nop,
        };
        instructions.push(instruction);
    }
    instructions.push(Instruction::Halt);

    (
        Program::new(instructions, constants, local_count).unwrap(),
        VmConfig {
            max_stack_depth,
            max_locals,
        },
    )
}

/**
 * Generate forward, backward, or self jump targets without invalid indices.
 */
fn generate_jump_target(rng: &mut DeterministicRng, index: usize, length: usize) -> u32 {
    let target = match rng.below(3) {
        0 => index,
        1 => index + 1 + rng.below(length - index - 1),
        _ => {
            if index == 0 {
                0
            } else {
                rng.below(index + 1)
            }
        }
    };
    u32::try_from(target).expect("generated target fits u32")
}
