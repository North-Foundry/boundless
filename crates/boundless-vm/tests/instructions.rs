mod support;

use boundless_bytecode::{Instruction, Value};
use boundless_vm::{StepOutcome, VmStatus};

use support::{config, machine, program};

/**
 * Verifies `Nop` advances the program counter without changing data.
 */
#[test]
fn nop_advances_without_changing_data() {
    let mut vm = machine(
        program(vec![Instruction::Nop, Instruction::Halt], Vec::new(), 0),
        config(4, 0),
    );

    assert_eq!(vm.step(), Ok(StepOutcome::Advanced));
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 1);
    assert!(vm.stack().is_empty());
}

/**
 * Verifies `PushConstant` supports every bytecode value variant.
 */
#[test]
fn push_constant_preserves_every_value_type() {
    let constants = vec![Value::Bool(true), Value::Integer(-7), Value::Float(1.5)];
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::PushConstant(1),
                Instruction::PushConstant(2),
                Instruction::Halt,
            ],
            constants.clone(),
            0,
        ),
        config(3, 0),
    );

    let outcome = vm.run(4).unwrap();

    assert_eq!(outcome.executed_instructions, 4);
    assert_eq!(vm.status(), VmStatus::Halted);
    assert_eq!(vm.stack(), constants.as_slice());
}

/**
 * Verifies `LoadLocal` pushes an initialized local value.
 */
#[test]
fn load_local_pushes_initialized_value() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::LoadLocal(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(50)],
            1,
        ),
        config(2, 1),
    );

    let outcome = vm.run(3).unwrap();

    assert_eq!(outcome.executed_instructions, 3);
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 3);
    assert_eq!(vm.stack(), &[Value::Integer(50)]);
    assert_eq!(vm.locals(), &[Some(Value::Integer(50))]);
}

/**
 * Verifies `StoreLocal` may overwrite an initialized local.
 */
#[test]
fn store_local_overwrites_initialized_value() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::PushConstant(1),
                Instruction::StoreLocal(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(10), Value::Integer(20)],
            1,
        ),
        config(2, 1),
    );

    vm.run(4).unwrap();

    assert_eq!(vm.locals(), &[Some(Value::Integer(20))]);
    assert!(vm.stack().is_empty());
}

/**
 * Verifies `Halt` leaves the program counter and operand stack unchanged.
 */
#[test]
fn halt_preserves_program_counter_and_stack() {
    let mut vm = machine(
        program(
            vec![Instruction::PushConstant(0), Instruction::Halt],
            vec![Value::Bool(true)],
            0,
        ),
        config(2, 0),
    );

    assert_eq!(vm.step(), Ok(StepOutcome::Advanced));
    assert_eq!(vm.step(), Ok(StepOutcome::Halted));

    assert_eq!(vm.status(), VmStatus::Halted);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.stack(), &[Value::Bool(true)]);
}

/**
 * Verifies floating-point values cross the VM without numerical transformation.
 */
#[test]
fn floating_point_values_are_transported_unchanged() {
    let constants = vec![
        Value::Float(0.0),
        Value::Float(f64::INFINITY),
        Value::Float(f64::NEG_INFINITY),
        Value::Float(f64::NAN),
        Value::Float(-0.0),
    ];
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::PushConstant(1),
                Instruction::PushConstant(2),
                Instruction::PushConstant(3),
                Instruction::PushConstant(4),
                Instruction::Halt,
            ],
            constants,
            0,
        ),
        config(5, 0),
    );

    vm.run(6).unwrap();

    let values = vm.stack();
    assert!(matches!(values[0], Value::Float(value) if value == 0.0));
    assert!(matches!(values[1], Value::Float(value) if value == f64::INFINITY));
    assert!(matches!(values[2], Value::Float(value) if value == f64::NEG_INFINITY));
    assert!(matches!(
        values[3],
        Value::Float(value) if value.to_bits() == f64::NAN.to_bits()
    ));
    assert!(matches!(
        values[4],
        Value::Float(value) if value.is_sign_negative() && value == 0.0
    ));
}
