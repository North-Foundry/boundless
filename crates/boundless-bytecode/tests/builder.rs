use boundless_bytecode::{Instruction, Program, ProgramBuilder, ValidationError, Value};

/**
 * Verifies constants receive sequential indices in registration order.
 */
#[test]
fn constants_receive_sequential_indices() {
    let mut builder = ProgramBuilder::new();

    assert_eq!(builder.add_constant(Value::Bool(true)), Ok(0));
    assert_eq!(builder.add_constant(Value::Integer(7)), Ok(1));
    assert_eq!(builder.add_constant(Value::Float(1.25)), Ok(2));
    builder.push(Instruction::Halt).unwrap();
    let program = builder.build().unwrap();

    assert_eq!(
        program.constants(),
        &[Value::Bool(true), Value::Integer(7), Value::Float(1.25)]
    );
}

/**
 * Verifies identical constants are registered without deduplication.
 */
#[test]
fn constants_are_not_deduplicated() {
    let mut builder = ProgramBuilder::new();

    assert_eq!(builder.add_constant(Value::Integer(7)), Ok(0));
    assert_eq!(builder.add_constant(Value::Integer(7)), Ok(1));
    builder.push(Instruction::Halt).unwrap();
    let program = builder.build().unwrap();

    assert_eq!(program.constants().len(), 2);
}

/**
 * Verifies local slots are declared with sequential indices.
 */
#[test]
fn local_slots_receive_sequential_indices() {
    let mut builder = ProgramBuilder::new();

    assert_eq!(builder.declare_local(), Ok(0));
    assert_eq!(builder.declare_local(), Ok(1));
    assert_eq!(builder.declare_local(), Ok(2));
    builder.push(Instruction::Halt).unwrap();
    let program = builder.build().unwrap();

    assert_eq!(program.local_count(), 3);
}

/**
 * Verifies preallocated storage preserves sequential constant and instruction indices.
 */
#[test]
fn capacity_builder_assigns_sequential_indices() {
    let mut builder = ProgramBuilder::with_capacity(4, 2);

    assert_eq!(builder.add_constant(Value::Bool(false)), Ok(0));
    assert_eq!(builder.add_constant(Value::Integer(8)), Ok(1));
    assert_eq!(builder.declare_local(), Ok(0));
    assert_eq!(builder.declare_local(), Ok(1));
    assert_eq!(builder.push(Instruction::Nop), Ok(0));
    assert_eq!(builder.push(Instruction::PushConstant(0)), Ok(1));
    assert_eq!(builder.push(Instruction::StoreLocal(0)), Ok(2));
    assert_eq!(builder.push(Instruction::Halt), Ok(3));

    let program = builder.build().unwrap();
    assert_eq!(
        program.instructions(),
        &[
            Instruction::Nop,
            Instruction::PushConstant(0),
            Instruction::StoreLocal(0),
            Instruction::Halt,
        ]
    );
    assert_eq!(program.constants().len(), 2);
    assert_eq!(program.local_count(), 2);
}

/**
 * Verifies zero-capacity and default builders start without instructions.
 */
#[test]
fn zero_capacity_and_default_builders_are_empty() {
    assert_eq!(
        ProgramBuilder::with_capacity(0, 0).build(),
        Err(ValidationError::EmptyProgram)
    );
    assert_eq!(
        ProgramBuilder::default().build(),
        Err(ValidationError::EmptyProgram)
    );
}

/**
 * Verifies appended instructions retain their order and return their indices.
 */
#[test]
fn instructions_are_appended_in_order() {
    let mut builder = ProgramBuilder::new();

    assert_eq!(builder.push(Instruction::Nop), Ok(0));
    assert_eq!(builder.push(Instruction::PushConstant(0)), Ok(1));
    assert_eq!(builder.push(Instruction::Halt), Ok(2));
    builder.add_constant(Value::Bool(false)).unwrap();
    let program = builder.build().unwrap();

    assert_eq!(
        program.instructions(),
        &[
            Instruction::Nop,
            Instruction::PushConstant(0),
            Instruction::Halt
        ]
    );
}

/**
 * Verifies the next instruction index tracks appends exactly.
 */
#[test]
fn next_instruction_index_tracks_appends() {
    let mut builder = ProgramBuilder::new();

    assert_eq!(builder.next_instruction_index(), Ok(0));
    builder.push(Instruction::Nop).unwrap();
    assert_eq!(builder.next_instruction_index(), Ok(1));
    builder.push(Instruction::Halt).unwrap();
    assert_eq!(builder.next_instruction_index(), Ok(2));
}

/**
 * Verifies a forward jump can reference an instruction appended later.
 */
#[test]
fn forward_jump_uses_a_future_absolute_index() {
    let mut builder = Program::builder();
    let target = builder.next_instruction_index().unwrap() + 2;

    builder.push(Instruction::Jump(target)).unwrap();
    builder.push(Instruction::Nop).unwrap();
    builder.push(Instruction::Halt).unwrap();
    let program = builder.build().unwrap();

    assert_eq!(program.instructions()[0], Instruction::Jump(2));
}

/**
 * Verifies a completed builder produces a validated program.
 */
#[test]
fn finalization_produces_a_valid_program() {
    let mut builder = ProgramBuilder::new();
    let constant = builder.add_constant(Value::Integer(9)).unwrap();
    let local = builder.declare_local().unwrap();
    builder.push(Instruction::PushConstant(constant)).unwrap();
    builder.push(Instruction::StoreLocal(local)).unwrap();
    builder.push(Instruction::Halt).unwrap();

    let program = builder.build().unwrap();

    assert_eq!(program.instructions().len(), 3);
    assert_eq!(program.constants(), &[Value::Integer(9)]);
    assert_eq!(program.local_count(), 1);
}

/**
 * Verifies finalization rejects an empty instruction sequence.
 */
#[test]
fn finalization_rejects_an_empty_program() {
    let builder = ProgramBuilder::new();

    assert_eq!(builder.build(), Err(ValidationError::EmptyProgram));
}

/**
 * Verifies finalization rejects an instruction sequence without a final halt.
 */
#[test]
fn finalization_rejects_a_program_without_a_final_halt() {
    let mut builder = ProgramBuilder::new();
    builder.push(Instruction::Nop).unwrap();

    assert_eq!(
        builder.build(),
        Err(ValidationError::MissingHalt {
            instruction_count: 1
        })
    );
}

/**
 * Verifies finalization rejects an out-of-range constant reference.
 */
#[test]
fn finalization_rejects_an_invalid_constant_reference() {
    let mut builder = ProgramBuilder::new();
    builder.push(Instruction::PushConstant(0)).unwrap();
    builder.push(Instruction::Halt).unwrap();

    assert_eq!(
        builder.build(),
        Err(ValidationError::ConstantIndexOutOfBounds {
            instruction_index: 0,
            constant_index: 0,
            constant_count: 0,
        })
    );
}
