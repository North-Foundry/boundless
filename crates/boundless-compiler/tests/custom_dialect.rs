use std::sync::Arc;

use boundless_bytecode::{Instruction as BytecodeInstruction, Value, ValueType};
use boundless_compiler::{CompileError, CompiledProgram, compile};
use boundless_gcode::{
    Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, InvocationOrigin,
    Parameter, Parser, ResolveErrorKind,
};
use boundless_vm::{HostError, HostOutcome, HostRegistry, StopReason, VmConfig};

struct Machine {
    dialect: Arc<Dialect<Self>>,
    program: CompiledProgram,
    events: Vec<i64>,
}

struct SelectEvent(InstructionDefinition);

impl Instruction<Machine> for SelectEvent {
    /**
     * Describe the application's custom modal instruction.
     */
    fn definition(&self) -> &InstructionDefinition {
        &self.0
    }

    /**
     * Record the event identifier carried by this invocation.
     */
    fn execute(
        &self,
        arguments: &Arguments,
        machine: &mut Machine,
    ) -> Result<(), InstructionError> {
        let event = arguments.integer("F").map_err(|error| {
            InstructionError::new("custom.invalid_event", "invalid event identifier")
                .with_source(error)
        })?;
        machine.events.push(event);
        Ok(())
    }
}

/**
 * Register an application-defined command with an implicitly repeating mode.
 */
fn custom_dialect() -> Dialect<Machine> {
    Dialect::builder("custom-events")
        .instruction(SelectEvent(
            InstructionDefinition::builder("M36")
                .modal_group("event")
                .implicit_modal()
                .parameter(Parameter::integer("F").required())
                .build()
                .unwrap(),
        ))
        .build()
        .unwrap()
}

/**
 * Interpret an invocation index using the application's dialect and context.
 */
fn dispatch(machine: &mut Machine, arguments: &[Value], _: &mut [Option<Value>]) -> HostOutcome {
    let [Value::Integer(invocation_index)] = arguments else {
        return HostOutcome::Failed(HostError::new(1));
    };
    let invocation = &machine.program.invocations()[usize::try_from(*invocation_index).unwrap()];
    let dialect = Arc::clone(&machine.dialect);
    let instruction = dialect
        .instruction(invocation.instruction.selector())
        .unwrap();
    let arguments = invocation.instruction.arguments().clone();
    match instruction.execute(&arguments, machine) {
        Ok(()) => HostOutcome::Completed,
        Err(_) => HostOutcome::Failed(HostError::new(1)),
    }
}

/**
 * Compile explicit and implicit custom commands and run the emitted bytecode
 * with an application-supplied host. The address F carries application data.
 */
#[test]
fn custom_dialect_compiles_and_runs_in_the_generic_vm() {
    let dialect = Arc::new(custom_dialect());
    let source_program = Parser::new().parse("M36 F0\n  F12").unwrap();
    let program = compile(&source_program, &dialect, "custom.event").unwrap();
    assert_eq!(
        program.bytecode().constants(),
        &[Value::Integer(0), Value::Integer(1)]
    );
    assert!(matches!(
        program.bytecode().instructions().last(),
        Some(BytecodeInstruction::Halt)
    ));
    let invocation = &program.invocations()[1];
    assert!(matches!(
        invocation.instruction.origin(),
        InvocationOrigin::Implicit { .. }
    ));
    assert_eq!((invocation.span.line(), invocation.span.column()), (2, 3));

    let [host_import] = program.bytecode().host_imports() else {
        panic!("expected exactly one host import");
    };
    assert_eq!(host_import.name(), "custom.event");
    assert_eq!(
        host_import.signature().parameter_types(),
        &[ValueType::Integer]
    );
    assert_eq!(host_import.signature().return_types(), &[]);
    let mut registry = HostRegistry::new();
    registry
        .register(
            host_import.name(),
            host_import.signature().clone(),
            dispatch,
        )
        .unwrap();
    let linked = registry.link(program.bytecode()).unwrap();
    let mut virtual_machine = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut machine = Machine {
        dialect,
        program,
        events: Vec::new(),
    };
    assert_eq!(
        virtual_machine.run(16, &mut machine).unwrap().reason,
        StopReason::Halted
    );
    assert_eq!(machine.events, [0, 12]);
}

/**
 * Preserve typed dialect errors and their original source location.
 */
#[test]
fn resolution_errors_preserve_the_source_location() {
    let source_program = Parser::new().parse("M36 F0\n  M99").unwrap();
    let error = compile(&source_program, &custom_dialect(), "custom.event").unwrap_err();
    let CompileError::Resolve(error) = error else {
        panic!("expected a dialect resolution error");
    };
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::UnknownInstruction { .. }
    ));
    assert_eq!((error.span().line(), error.span().column()), (2, 3));
}
