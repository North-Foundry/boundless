use boundless_bytecode::{Instruction, Program, ValidationError, Value};

/**
 * Verifies the smallest possible program is structurally valid.
 */
#[test]
fn halt_only_program_is_valid() {
    let program = Program::new(vec![Instruction::Halt], Vec::new(), 0).unwrap();

    assert_eq!(program.instructions(), &[Instruction::Halt]);
}

/**
 * Verifies every constant in a pool of several values can be referenced.
 */
#[test]
fn multiple_constants_are_valid() {
    let program = Program::new(
        vec![
            Instruction::PushConstant(0),
            Instruction::PushConstant(1),
            Instruction::PushConstant(2),
            Instruction::Halt,
        ],
        vec![
            Value::Bool(false),
            Value::Integer(i64::MIN),
            Value::Float(f64::MAX),
        ],
        0,
    )
    .unwrap();

    assert_eq!(program.constants().len(), 3);
}

/**
 * Verifies load and store references within the declared slots are valid.
 */
#[test]
fn local_references_are_valid() {
    let program = Program::new(
        vec![
            Instruction::PushConstant(0),
            Instruction::StoreLocal(1),
            Instruction::LoadLocal(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(5)],
        2,
    )
    .unwrap();

    assert_eq!(program.local_count(), 2);
}

/**
 * Verifies a jump may target a later existing instruction.
 */
#[test]
fn forward_jump_is_valid() {
    let program = Program::new(
        vec![Instruction::Jump(2), Instruction::Nop, Instruction::Halt],
        Vec::new(),
        0,
    )
    .unwrap();

    assert_eq!(program.instructions()[0], Instruction::Jump(2));
}

/**
 * Verifies a jump may target an earlier existing instruction.
 */
#[test]
fn backward_jump_is_valid() {
    let program = Program::new(
        vec![Instruction::Nop, Instruction::Jump(0), Instruction::Halt],
        Vec::new(),
        0,
    )
    .unwrap();

    assert_eq!(program.instructions()[1], Instruction::Jump(0));
}

/**
 * Verifies a conditional jump may target a later existing instruction.
 */
#[test]
fn conditional_jump_is_valid() {
    let program = Program::new(
        vec![
            Instruction::PushConstant(0),
            Instruction::JumpIfFalse(3),
            Instruction::Nop,
            Instruction::Halt,
        ],
        vec![Value::Bool(false)],
        0,
    )
    .unwrap();

    assert_eq!(program.instructions()[1], Instruction::JumpIfFalse(3));
}

/**
 * Verifies a jump may target the final halt instruction.
 */
#[test]
fn jump_to_final_halt_is_valid() {
    let program =
        Program::new(vec![Instruction::Jump(1), Instruction::Halt], Vec::new(), 0).unwrap();

    assert_eq!(program.instructions()[0], Instruction::Jump(1));
}

/**
 * Verifies an empty instruction sequence is rejected.
 */
#[test]
fn empty_program_is_rejected() {
    assert_eq!(
        Program::new(Vec::new(), Vec::new(), 0),
        Err(ValidationError::EmptyProgram)
    );
}

/**
 * Verifies a constant reference equal to the pool length is rejected.
 */
#[test]
fn out_of_bounds_constant_reference_is_rejected() {
    assert_eq!(
        Program::new(
            vec![Instruction::PushConstant(1), Instruction::Halt],
            vec![Value::Bool(true)],
            0,
        ),
        Err(ValidationError::ConstantIndexOutOfBounds {
            instruction_index: 0,
            constant_index: 1,
            constant_count: 1,
        })
    );
}

/**
 * Verifies an out-of-bounds local load is rejected with its instruction index.
 */
#[test]
fn out_of_bounds_local_load_is_rejected() {
    assert_eq!(
        Program::new(
            vec![Instruction::LoadLocal(2), Instruction::Halt],
            Vec::new(),
            2,
        ),
        Err(ValidationError::LocalIndexOutOfBounds {
            instruction_index: 0,
            local_index: 2,
            local_count: 2,
        })
    );
}

/**
 * Verifies an out-of-bounds local store is rejected with its instruction index.
 */
#[test]
fn out_of_bounds_local_store_is_rejected() {
    assert_eq!(
        Program::new(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(1),
                Instruction::Halt,
            ],
            vec![Value::Integer(1)],
            1,
        ),
        Err(ValidationError::LocalIndexOutOfBounds {
            instruction_index: 1,
            local_index: 1,
            local_count: 1,
        })
    );
}

/**
 * Verifies an unconditional jump beyond the instruction sequence is rejected.
 */
#[test]
fn out_of_bounds_unconditional_jump_is_rejected() {
    assert_eq!(
        Program::new(vec![Instruction::Jump(5), Instruction::Halt], Vec::new(), 0,),
        Err(ValidationError::JumpTargetOutOfBounds {
            instruction_index: 0,
            target_index: 5,
            instruction_count: 2,
        })
    );
}

/**
 * Verifies an out-of-bounds conditional jump identifies the jump instruction.
 */
#[test]
fn out_of_bounds_conditional_jump_is_rejected() {
    assert_eq!(
        Program::new(
            vec![
                Instruction::PushConstant(0),
                Instruction::JumpIfFalse(7),
                Instruction::Halt,
            ],
            vec![Value::Bool(true)],
            0,
        ),
        Err(ValidationError::JumpTargetOutOfBounds {
            instruction_index: 1,
            target_index: 7,
            instruction_count: 3,
        })
    );
}

/**
 * Verifies a jump to exactly the instruction count is rejected.
 */
#[test]
fn jump_to_instruction_count_is_rejected() {
    assert_eq!(
        Program::new(
            vec![Instruction::Jump(3), Instruction::Nop, Instruction::Halt],
            Vec::new(),
            0,
        ),
        Err(ValidationError::JumpTargetOutOfBounds {
            instruction_index: 0,
            target_index: 3,
            instruction_count: 3,
        })
    );
}

/**
 * Verifies a program whose final instruction is not halt is rejected.
 */
#[test]
fn program_not_ending_with_halt_is_rejected() {
    assert_eq!(
        Program::new(
            vec![Instruction::PushConstant(0), Instruction::Nop],
            vec![Value::Integer(3)],
            0,
        ),
        Err(ValidationError::MissingHalt {
            instruction_count: 2,
        })
    );
}

/**
 * Verifies direct construction and builder finalization report the same defect.
 */
#[test]
fn direct_and_builder_validation_agree() {
    let direct = Program::new(
        vec![Instruction::Jump(3), Instruction::Nop, Instruction::Halt],
        Vec::new(),
        0,
    )
    .unwrap_err();

    let mut builder = Program::builder();
    builder.push(Instruction::Jump(3)).unwrap();
    builder.push(Instruction::Nop).unwrap();
    builder.push(Instruction::Halt).unwrap();
    let built = builder.build().unwrap_err();

    assert_eq!(
        direct,
        ValidationError::JumpTargetOutOfBounds {
            instruction_index: 0,
            target_index: 3,
            instruction_count: 3,
        }
    );
    assert_eq!(built, direct);
}
