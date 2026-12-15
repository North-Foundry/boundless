use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, ProgramBuilder, ValidationError,
    ValueType,
};

// Verify const-context access. `forget` avoids the non-const Vec destructor.
const _: () = {
    let signature = HostFunctionSignature::new(Vec::new(), Vec::new());
    assert!(signature.parameter_types().is_empty());
    assert!(signature.return_types().is_empty());
    assert!(signature.parameter_count() == 0);
    assert!(signature.return_count() == 0);
    std::mem::forget(signature);
};

/**
 * Verifies host imports and host calls can be built and inspected.
 */
#[test]
fn builder_registers_host_imports_and_emits_calls() {
    let no_op = HostFunctionSignature::new(Vec::new(), Vec::new());
    let mixed = HostFunctionSignature::new(
        vec![
            ValueType::Bool,
            ValueType::Integer,
            ValueType::Float,
            ValueType::Integer,
        ],
        vec![ValueType::Float, ValueType::Bool, ValueType::Integer],
    );
    let mut builder = ProgramBuilder::new();

    assert_eq!(builder.add_host_import("noop", no_op.clone()), Ok(0));
    assert_eq!(builder.add_host_import("mixed", mixed.clone()), Ok(1));
    assert_eq!(builder.push_host_call(0), Ok(0));
    assert_eq!(builder.push(Instruction::CallHost(1)), Ok(1));
    assert_eq!(builder.push(Instruction::Halt), Ok(2));
    let program = builder.build().unwrap();

    assert_eq!(
        program.instructions(),
        &[
            Instruction::CallHost(0),
            Instruction::CallHost(1),
            Instruction::Halt,
        ]
    );
    assert_eq!(program.host_imports().len(), 2);
    assert_eq!(program.host_imports()[0].name(), "noop");
    assert_eq!(program.host_imports()[0].signature(), &no_op);
    assert_eq!(program.host_imports()[0].signature().parameter_count(), 0);
    assert_eq!(program.host_imports()[0].signature().return_count(), 0);
    assert_eq!(program.host_imports()[1].name(), "mixed");
    assert_eq!(program.host_imports()[1].signature(), &mixed);
    assert_eq!(
        program.host_imports()[1].signature().parameter_types(),
        &[
            ValueType::Bool,
            ValueType::Integer,
            ValueType::Float,
            ValueType::Integer,
        ]
    );
    assert_eq!(
        program.host_imports()[1].signature().return_types(),
        &[ValueType::Float, ValueType::Bool, ValueType::Integer]
    );
}

/**
 * Verifies direct construction preserves import metadata and zero signatures.
 */
#[test]
fn direct_construction_accepts_host_imports() {
    let signature = HostFunctionSignature::new(Vec::new(), vec![ValueType::Integer]);
    let import = HostImport::new("answer", signature.clone());
    let program = Program::new_with_host_imports(
        vec![Instruction::CallHost(0), Instruction::Halt],
        Vec::new(),
        0,
        vec![import],
    )
    .unwrap();

    assert_eq!(program.host_imports().len(), 1);
    assert_eq!(program.host_imports()[0].name(), "answer");
    assert_eq!(program.host_imports()[0].signature(), &signature);
    assert_eq!(program.host_imports()[0].signature().parameter_count(), 0);
    assert_eq!(program.host_imports()[0].signature().return_count(), 1);
}

/**
 * Verifies existing programs without imports remain valid and have an empty table.
 */
#[test]
fn programs_without_host_imports_are_unchanged() {
    let program = Program::new(vec![Instruction::Nop, Instruction::Halt], Vec::new(), 0).unwrap();
    assert!(program.host_imports().is_empty());

    let mut builder = ProgramBuilder::new();
    builder.push(Instruction::Halt).unwrap();
    let built = builder.build().unwrap();
    assert!(built.host_imports().is_empty());
}

/**
 * Verifies host calls reject indices outside the import table.
 */
#[test]
fn out_of_bounds_host_import_reference_is_rejected() {
    assert_eq!(
        Program::new(
            vec![Instruction::CallHost(0), Instruction::Halt],
            Vec::new(),
            0
        ),
        Err(ValidationError::HostImportIndexOutOfBounds {
            instruction_index: 0,
            host_import_index: 0,
            host_import_count: 0,
        })
    );

    let import = HostImport::new("noop", HostFunctionSignature::new(Vec::new(), Vec::new()));
    assert_eq!(
        Program::new_with_host_imports(
            vec![Instruction::CallHost(1), Instruction::Halt],
            Vec::new(),
            0,
            vec![import],
        ),
        Err(ValidationError::HostImportIndexOutOfBounds {
            instruction_index: 0,
            host_import_index: 1,
            host_import_count: 1,
        })
    );

    let mut builder = ProgramBuilder::new();
    builder.push_host_call(0).unwrap();
    builder.push(Instruction::Halt).unwrap();
    assert_eq!(
        builder.build(),
        Err(ValidationError::HostImportIndexOutOfBounds {
            instruction_index: 0,
            host_import_index: 0,
            host_import_count: 0,
        })
    );
}

/**
 * Verifies empty host function names are rejected by builder and program validation.
 */
#[test]
fn empty_host_function_names_are_rejected() {
    let signature = HostFunctionSignature::new(Vec::new(), Vec::new());
    let mut builder = ProgramBuilder::new();

    assert_eq!(
        builder.add_host_import("", signature.clone()),
        Err(ValidationError::EmptyHostFunctionName { import_index: 0 })
    );
    assert_eq!(builder.add_host_import("valid", signature.clone()), Ok(0));
    assert_eq!(
        builder.add_host_import("", signature.clone()),
        Err(ValidationError::EmptyHostFunctionName { import_index: 1 })
    );
    builder.push(Instruction::Halt).unwrap();
    let built = builder.build().unwrap();
    assert_eq!(built.host_imports().len(), 1);
    assert_eq!(built.host_imports()[0].name(), "valid");

    let invalid = HostImport::new("", signature.clone());
    assert_eq!(
        Program::new_with_host_imports(vec![Instruction::Halt], Vec::new(), 0, vec![invalid],),
        Err(ValidationError::EmptyHostFunctionName { import_index: 0 })
    );

    let valid = HostImport::new("valid", signature);
    let invalid = HostImport::new("", HostFunctionSignature::new(Vec::new(), Vec::new()));
    assert_eq!(
        Program::new_with_host_imports(
            vec![Instruction::Halt],
            Vec::new(),
            0,
            vec![valid, invalid],
        ),
        Err(ValidationError::EmptyHostFunctionName { import_index: 1 })
    );
}
