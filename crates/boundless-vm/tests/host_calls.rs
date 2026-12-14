use std::sync::Arc;

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    Host, HostError, HostFunctionId, HostOutcome, RunOutcome, StepOutcome, StopReason,
    VirtualMachine, VmConfig, VmError, VmInitError, VmStatus,
};

#[derive(Clone)]
struct ScriptedResponse {
    outcome: HostOutcome,
    results: Vec<Value>,
}

impl ScriptedResponse {
    /**
     * Create a successful response that writes the supplied results.
     */
    fn completed(results: Vec<Value>) -> Self {
        Self {
            outcome: HostOutcome::Completed,
            results,
        }
    }

    /**
     * Create a host-reported failure response.
     */
    fn failed(code: u32) -> Self {
        Self {
            outcome: HostOutcome::Failed(HostError::new(code)),
            results: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
struct RecordedCall {
    function: HostFunctionId,
    arguments: Vec<Value>,
    initial_results: Vec<Value>,
}

struct ScriptedHost {
    responses: Vec<ScriptedResponse>,
    calls: Vec<RecordedCall>,
}

impl ScriptedHost {
    /**
     * Create a host that consumes one scripted response per invocation.
     */
    fn new(responses: Vec<ScriptedResponse>) -> Self {
        Self {
            responses,
            calls: Vec::new(),
        }
    }
}

impl Host for ScriptedHost {
    /**
     * Record the invocation and apply the next scripted response.
     */
    fn invoke(
        &mut self,
        function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Value],
    ) -> HostOutcome {
        self.calls.push(RecordedCall {
            function,
            arguments: arguments.to_vec(),
            initial_results: results.to_vec(),
        });
        let response = self.responses.remove(0);
        for (slot, value) in results.iter_mut().zip(response.results) {
            *slot = value;
        }
        response.outcome
    }
}

/**
 * Build a typed host import with the supplied signature.
 */
fn import(name: &str, parameters: Vec<ValueType>, results: Vec<ValueType>) -> HostImport {
    HostImport::new(name, HostFunctionSignature::new(parameters, results))
}

/**
 * Build a validated program containing host imports.
 */
fn host_program(
    instructions: Vec<Instruction>,
    constants: Vec<Value>,
    local_count: u32,
    imports: Vec<HostImport>,
) -> Arc<Program> {
    Arc::new(Program::new_with_host_imports(instructions, constants, local_count, imports).unwrap())
}

/**
 * Build a VM configuration with explicit stack and local limits.
 */
fn config(max_stack_depth: usize, max_locals: usize) -> VmConfig {
    VmConfig {
        max_stack_depth,
        max_locals,
    }
}

/**
 * Verifies zero-argument, zero-result calls, numeric ids, and step_with_host.
 */
#[test]
fn zero_argument_zero_result_call_uses_program_local_id() {
    let program = host_program(
        vec![Instruction::CallHost(1), Instruction::Halt],
        Vec::new(),
        0,
        vec![
            import("unused", Vec::new(), Vec::new()),
            import("noop", Vec::new(), Vec::new()),
        ],
    );
    let mut host = ScriptedHost::new(vec![ScriptedResponse::completed(Vec::new())]);
    let mut vm = VirtualMachine::new(program, config(1, 0)).unwrap();

    assert_eq!(vm.step_with_host(&mut host), Ok(StepOutcome::Advanced));
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 1);
    assert!(vm.stack().is_empty());
    assert!(vm.locals().is_empty());
    assert_eq!(host.calls.len(), 1);
    assert_eq!(host.calls[0].function, HostFunctionId::new(1));
    assert_eq!(host.calls[0].function.index(), 1);
    assert!(host.calls[0].arguments.is_empty());
    assert!(host.calls[0].initial_results.is_empty());

    assert_eq!(vm.step_with_host(&mut host), Ok(StepOutcome::Halted));
    assert_eq!(vm.status(), VmStatus::Halted);
    assert_eq!(host.calls.len(), 1);
}

/**
 * Verifies a single-argument, single-result host call commits its result.
 */
#[test]
fn single_argument_single_result_call_commits_result() {
    let program = host_program(
        vec![
            Instruction::PushConstant(0),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(5)],
        0,
        vec![import(
            "increment",
            vec![ValueType::Integer],
            vec![ValueType::Integer],
        )],
    );
    let mut host = ScriptedHost::new(vec![ScriptedResponse::completed(vec![Value::Integer(11)])]);
    let mut vm = VirtualMachine::new(program, config(2, 0)).unwrap();

    let outcome = vm.run_with_host(10, &mut host).unwrap();

    assert_eq!(
        outcome,
        RunOutcome {
            executed_instructions: 3,
            reason: StopReason::Halted,
        }
    );
    assert_eq!(vm.stack(), &[Value::Integer(11)]);
    assert_eq!(vm.status(), VmStatus::Halted);
    assert_eq!(host.calls.len(), 1);
    assert_eq!(host.calls[0].arguments, vec![Value::Integer(5)]);
    assert_eq!(host.calls[0].initial_results, vec![Value::Bool(false)]);
}

/**
 * Verifies argument order, multiple results, and unrelated state preservation.
 */
#[test]
fn mixed_signature_preserves_order_stack_and_locals() {
    let program = host_program(
        vec![
            Instruction::PushConstant(4),
            Instruction::StoreLocal(0),
            Instruction::PushConstant(0),
            Instruction::PushConstant(1),
            Instruction::PushConstant(2),
            Instruction::PushConstant(3),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![
            Value::Integer(10),
            Value::Integer(20),
            Value::Bool(true),
            Value::Float(1.5),
            Value::Integer(99),
        ],
        1,
        vec![import(
            "compute",
            vec![ValueType::Integer, ValueType::Bool, ValueType::Float],
            vec![ValueType::Integer, ValueType::Bool],
        )],
    );
    let mut host = ScriptedHost::new(vec![ScriptedResponse::completed(vec![
        Value::Integer(30),
        Value::Bool(false),
    ])]);
    let mut vm = VirtualMachine::new(program, config(4, 1)).unwrap();

    let outcome = vm.run_with_host(20, &mut host).unwrap();

    assert_eq!(outcome.executed_instructions, 8);
    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(host.calls.len(), 1);
    assert_eq!(
        host.calls[0].arguments,
        vec![Value::Integer(20), Value::Bool(true), Value::Float(1.5)]
    );
    assert_eq!(
        host.calls[0].initial_results,
        vec![Value::Bool(false), Value::Bool(false)]
    );
    assert_eq!(
        vm.stack(),
        &[Value::Integer(10), Value::Integer(30), Value::Bool(false)]
    );
    assert_eq!(vm.locals(), &[Some(Value::Integer(99))]);
}

/**
 * Verifies repeated calls clear stale results and preserve numeric ids.
 */
#[test]
fn repeated_calls_reinitialize_result_slots_and_preserve_ids() {
    let program = host_program(
        vec![
            Instruction::CallHost(0),
            Instruction::CallHost(1),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        Vec::new(),
        0,
        vec![
            import("first", Vec::new(), vec![ValueType::Integer]),
            import("second", Vec::new(), vec![ValueType::Integer]),
        ],
    );
    let mut host = ScriptedHost::new(vec![
        ScriptedResponse::completed(vec![Value::Integer(1)]),
        ScriptedResponse::completed(vec![Value::Integer(2)]),
        ScriptedResponse::completed(vec![Value::Integer(3)]),
    ]);
    let mut vm = VirtualMachine::new(program, config(3, 0)).unwrap();

    vm.run_with_host(10, &mut host).unwrap();

    assert_eq!(
        vm.stack(),
        &[Value::Integer(1), Value::Integer(2), Value::Integer(3)]
    );
    assert_eq!(
        host.calls
            .iter()
            .map(|call| call.function.index())
            .collect::<Vec<_>>(),
        vec![0, 1, 0]
    );
    for call in &host.calls {
        assert!(call.arguments.is_empty());
        assert_eq!(call.initial_results, vec![Value::Bool(false)]);
    }
}

/**
 * Verifies executing a host call without a host returns a typed fault.
 */
#[test]
fn missing_host_faults_without_modifying_state() {
    let program = host_program(
        vec![
            Instruction::PushConstant(0),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(7)],
        0,
        vec![import("noop", Vec::new(), Vec::new())],
    );
    let vm_config = config(2, 0);
    let expected_error = VmError::MissingHost {
        program_counter: 1,
        function_index: 0,
    };

    let mut step_vm = VirtualMachine::new(Arc::clone(&program), vm_config).unwrap();
    assert_eq!(step_vm.step(), Ok(StepOutcome::Advanced));
    assert_eq!(step_vm.step(), Err(expected_error.clone()));
    assert_eq!(step_vm.status(), VmStatus::Faulted);
    assert_eq!(step_vm.program_counter(), 1);
    assert_eq!(step_vm.stack(), &[Value::Integer(7)]);

    let mut run_vm = VirtualMachine::new(program, vm_config).unwrap();
    assert_eq!(run_vm.run(10), Err(expected_error));
    assert_eq!(run_vm.status(), VmStatus::Faulted);
    assert_eq!(run_vm.program_counter(), 1);
    assert_eq!(run_vm.stack(), &[Value::Integer(7)]);
}

/**
 * Verifies argument count validation occurs before host invocation.
 */
#[test]
fn insufficient_arguments_are_rejected_before_invocation() {
    let program = host_program(
        vec![
            Instruction::PushConstant(0),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(5)],
        0,
        vec![import(
            "needs_two",
            vec![ValueType::Integer, ValueType::Bool],
            Vec::new(),
        )],
    );
    let mut host = ScriptedHost::new(vec![ScriptedResponse::completed(Vec::new())]);
    let mut vm = VirtualMachine::new(program, config(2, 0)).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::InsufficientHostArguments {
            program_counter: 1,
            function_index: 0,
            required: 2,
            available: 1,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.stack(), &[Value::Integer(5)]);
    assert!(host.calls.is_empty());
}

/**
 * Verifies argument type validation occurs before host invocation.
 */
#[test]
fn invalid_argument_type_is_rejected_before_invocation() {
    let program = host_program(
        vec![
            Instruction::PushConstant(0),
            Instruction::PushConstant(1),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(5), Value::Float(1.0)],
        0,
        vec![import(
            "typed",
            vec![ValueType::Integer, ValueType::Bool],
            Vec::new(),
        )],
    );
    let mut host = ScriptedHost::new(vec![ScriptedResponse::completed(Vec::new())]);
    let mut vm = VirtualMachine::new(program, config(2, 0)).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::InvalidHostArgumentType {
            program_counter: 2,
            function_index: 0,
            argument_index: 1,
            expected: ValueType::Bool,
            actual: ValueType::Float,
        })
    );
    assert_eq!(vm.stack(), &[Value::Integer(5), Value::Float(1.0)]);
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert!(host.calls.is_empty());
}

/**
 * Verifies result stack capacity is checked before host invocation.
 */
#[test]
fn insufficient_result_stack_capacity_is_rejected_before_invocation() {
    let program = host_program(
        vec![
            Instruction::PushConstant(0),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(7)],
        0,
        vec![import(
            "pair",
            Vec::new(),
            vec![ValueType::Integer, ValueType::Integer],
        )],
    );
    let mut host = ScriptedHost::new(vec![ScriptedResponse::completed(vec![
        Value::Integer(1),
        Value::Integer(2),
    ])]);
    let mut vm = VirtualMachine::new(program, config(2, 0)).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::StackOverflow {
            program_counter: 1,
            max_stack_depth: 2,
        })
    );
    assert_eq!(vm.stack(), &[Value::Integer(7)]);
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert!(host.calls.is_empty());
}

/**
 * Verifies invalid host results fault without committing or retrying.
 */
#[test]
fn invalid_host_results_fault_without_committing_or_retrying() {
    let program = host_program(
        vec![
            Instruction::PushConstant(0),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(5)],
        0,
        vec![import(
            "expect_bool_second",
            vec![ValueType::Integer],
            vec![ValueType::Integer, ValueType::Bool],
        )],
    );
    let mut host = ScriptedHost::new(vec![ScriptedResponse::completed(vec![
        Value::Integer(9),
        Value::Integer(1),
    ])]);
    let mut vm = VirtualMachine::new(program, config(2, 0)).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::InvalidHostResultType {
            program_counter: 1,
            function_index: 0,
            result_index: 1,
            expected: ValueType::Bool,
            actual: ValueType::Integer,
        })
    );
    assert_eq!(vm.stack(), &[Value::Integer(5)]);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(host.calls.len(), 1);

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::InvalidExecutionState {
            status: VmStatus::Faulted,
        })
    );
    assert_eq!(host.calls.len(), 1);
}

/**
 * Verifies host-reported failures preserve prior work and VM instruction state.
 */
#[test]
fn host_failure_faults_and_preserves_prior_state() {
    let program = host_program(
        vec![
            Instruction::PushConstant(0),
            Instruction::StoreLocal(0),
            Instruction::PushConstant(1),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(50), Value::Integer(9)],
        1,
        vec![import("fail", vec![ValueType::Integer], Vec::new())],
    );
    let mut host = ScriptedHost::new(vec![ScriptedResponse::failed(42)]);
    let mut vm = VirtualMachine::new(program, config(1, 1)).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::HostFailed {
            program_counter: 3,
            function_index: 0,
            error: HostError::new(42),
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 3);
    assert_eq!(vm.stack(), &[Value::Integer(9)]);
    assert_eq!(vm.locals(), &[Some(Value::Integer(50))]);
    assert_eq!(host.calls.len(), 1);

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::InvalidExecutionState {
            status: VmStatus::Faulted,
        })
    );
    assert_eq!(host.calls.len(), 1);
}

/**
 * Verifies host result storage is bounded by configuration during initialization.
 */
#[test]
fn host_result_limit_is_validated_at_initialization() {
    let three_results = host_program(
        vec![Instruction::Halt],
        Vec::new(),
        0,
        vec![import(
            "three",
            Vec::new(),
            vec![ValueType::Integer, ValueType::Integer, ValueType::Integer],
        )],
    );
    let error = VirtualMachine::new(three_results, config(2, 0))
        .err()
        .expect("result limit should reject initialization");
    assert_eq!(
        error,
        VmInitError::HostResultLimitExceeded {
            result_count: 3,
            max_stack_depth: 2,
        }
    );

    let no_results = host_program(
        vec![Instruction::Halt],
        Vec::new(),
        0,
        vec![import("empty", Vec::new(), Vec::new())],
    );
    assert!(VirtualMachine::new(no_results, config(0, 0)).is_ok());
}

/**
 * Verifies host call execution is invariant across budget partitions and APIs.
 */
#[test]
fn host_calls_are_partition_invariant() {
    let plan = || {
        host_program(
            vec![
                Instruction::CallHost(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            Vec::new(),
            0,
            vec![import("tick", Vec::new(), vec![ValueType::Integer])],
        )
    };
    let responses = || {
        vec![
            ScriptedResponse::completed(vec![Value::Integer(1)]),
            ScriptedResponse::completed(vec![Value::Integer(2)]),
        ]
    };

    let mut single_host = ScriptedHost::new(responses());
    let mut single = VirtualMachine::new(plan(), config(2, 0)).unwrap();
    let single_outcome = single.run_with_host(100, &mut single_host).unwrap();
    assert_eq!(single_outcome.executed_instructions, 3);
    assert_eq!(single_outcome.reason, StopReason::Halted);

    let mut repeated_host = ScriptedHost::new(responses());
    let mut repeated = VirtualMachine::new(plan(), config(2, 0)).unwrap();
    let mut repeated_executed = 0;
    loop {
        let outcome = repeated.run_with_host(1, &mut repeated_host).unwrap();
        repeated_executed += outcome.executed_instructions;
        if outcome.reason == StopReason::Halted {
            break;
        }
    }

    let mut step_host = ScriptedHost::new(responses());
    let mut stepped = VirtualMachine::new(plan(), config(2, 0)).unwrap();
    let mut step_executed = 0;
    loop {
        match stepped.step_with_host(&mut step_host).unwrap() {
            StepOutcome::Advanced => step_executed += 1,
            StepOutcome::Halted => {
                step_executed += 1;
                break;
            }
            StepOutcome::HostWouldBlock => panic!("scripted host should not block"),
        }
    }

    assert_eq!(repeated_executed, 3);
    assert_eq!(step_executed, 3);
    for (vm, host) in [
        (&single, &single_host),
        (&repeated, &repeated_host),
        (&stepped, &step_host),
    ] {
        assert_eq!(vm.status(), VmStatus::Halted);
        assert_eq!(vm.program_counter(), 2);
        assert_eq!(vm.stack(), &[Value::Integer(1), Value::Integer(2)]);
        assert_eq!(host.calls.len(), 2);
        assert_eq!(host.calls[0].function, HostFunctionId::new(0));
        assert_eq!(host.calls[1].function, HostFunctionId::new(0));
        assert!(host.calls.iter().all(|call| call.arguments.is_empty()));
    }
}

/**
 * Verifies host arguments and results preserve exact floating-point bit patterns.
 */
#[test]
fn host_calls_preserve_floating_point_bits() {
    let input_bits = 0x7ff8_0000_0000_1234;
    let output_bits = 0xfff8_0000_0000_5678;
    let program = host_program(
        vec![
            Instruction::PushConstant(0),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![Value::Float(f64::from_bits(input_bits))],
        0,
        vec![import(
            "nan_transform",
            vec![ValueType::Float],
            vec![ValueType::Float],
        )],
    );
    let mut host = ScriptedHost::new(vec![ScriptedResponse::completed(vec![Value::Float(
        f64::from_bits(output_bits),
    )])]);
    let mut vm = VirtualMachine::new(program, config(1, 0)).unwrap();

    let outcome = vm.run_with_host(10, &mut host).unwrap();

    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(host.calls.len(), 1);
    let Value::Float(argument) = host.calls[0].arguments[0] else {
        panic!("expected float argument");
    };
    assert_eq!(argument.to_bits(), input_bits);
    let Value::Float(result) = vm.stack()[0] else {
        panic!("expected float result");
    };
    assert_eq!(result.to_bits(), output_bits);
}
