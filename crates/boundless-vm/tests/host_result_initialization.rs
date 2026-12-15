use std::collections::VecDeque;
use std::sync::Arc;

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    Host, HostError, HostFunctionId, HostOutcome, HostRegistry, StopReason, VirtualMachine,
    VmConfig, VmError, VmStatus,
};

/// Scripted result writes and outcome for one host invocation.
enum ScriptedResult {
    Completed(Vec<Option<Value>>),
    Failed {
        code: u32,
        results: Vec<Option<Value>>,
    },
}

/// Host that records initial result storage and applies scripted writes.
struct ScriptedHost {
    script: VecDeque<ScriptedResult>,
    initial_results: Vec<Vec<Option<Value>>>,
    arguments: Vec<Vec<Value>>,
    calls: usize,
}

impl ScriptedHost {
    /**
     * Create a host that consumes one scripted result write per invocation.
     */
    fn new(script: Vec<ScriptedResult>) -> Self {
        Self {
            script: script.into(),
            initial_results: Vec::new(),
            arguments: Vec::new(),
            calls: 0,
        }
    }
}

impl Host for ScriptedHost {
    /**
     * Record the invocation state, then apply the next scripted write set.
     */
    fn invoke(
        &mut self,
        _function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome {
        self.calls += 1;
        self.initial_results.push(results.to_vec());
        self.arguments.push(arguments.to_vec());
        let scripted = self.script.pop_front().expect("scripted response");
        match scripted {
            ScriptedResult::Completed(writes) => {
                for (slot, value) in results.iter_mut().zip(writes) {
                    *slot = value;
                }
                HostOutcome::Completed
            }
            ScriptedResult::Failed {
                code,
                results: writes,
            } => {
                for (slot, value) in results.iter_mut().zip(writes) {
                    *slot = value;
                }
                HostOutcome::Failed(HostError::new(code))
            }
        }
    }
}

/**
 * Build a validated host import from explicit parameter and return types.
 */
fn import(name: &str, parameters: Vec<ValueType>, returns: Vec<ValueType>) -> HostImport {
    HostImport::new(name, HostFunctionSignature::new(parameters, returns))
}

/**
 * Build a program that calls one zero-argument import and halts.
 */
fn result_program(return_types: Vec<ValueType>) -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![Instruction::CallHost(0), Instruction::Halt],
            Vec::new(),
            0,
            vec![import("custom.result", Vec::new(), return_types)],
        )
        .unwrap(),
    )
}

/**
 * Run a single-result program and return the VM error or final value.
 */
fn run_single_result(
    result_type: ValueType,
    writes: Vec<Option<Value>>,
) -> (Result<(), VmError>, VirtualMachine, ScriptedHost) {
    let program = result_program(vec![result_type]);
    let mut host = ScriptedHost::new(vec![ScriptedResult::Completed(writes)]);
    let mut vm = VirtualMachine::new(
        program,
        VmConfig {
            max_stack_depth: 1,
            max_locals: 0,
        },
    )
    .unwrap();
    let result = vm.run_with_host(10, &mut host).map(|outcome| {
        assert_eq!(outcome.reason, StopReason::Halted);
    });
    (result, vm, host)
}

/**
 * Extract the raw bits of a floating-point stack value.
 */
fn float_bits(value: Value) -> u64 {
    match value {
        Value::Float(float) => float.to_bits(),
        other => panic!("expected float, received {other:?}"),
    }
}

/**
 * Verifies explicit boolean false and true results are accepted.
 */
#[test]
fn explicit_boolean_results_are_accepted() {
    for expected in [false, true] {
        let (result, vm, host) =
            run_single_result(ValueType::Bool, vec![Some(Value::Bool(expected))]);
        result.expect("explicit boolean result should complete");
        assert_eq!(vm.stack(), &[Value::Bool(expected)]);
        assert_eq!(host.initial_results, vec![vec![None]]);
    }
}

/**
 * Verifies a missing boolean result faults instead of defaulting to false.
 */
#[test]
fn missing_boolean_result_is_rejected() {
    let (result, vm, host) = run_single_result(ValueType::Bool, Vec::new());
    assert_eq!(
        result,
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 0,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());
    assert_eq!(host.calls, 1);
    assert_eq!(host.initial_results, vec![vec![None]]);
}

/**
 * Verifies explicit integer zero is accepted and a missing integer faults.
 */
#[test]
fn integer_zero_is_explicit_but_missing_integer_is_rejected() {
    let (result, vm, _) = run_single_result(ValueType::Integer, vec![Some(Value::Integer(0))]);
    result.expect("explicit integer zero should complete");
    assert_eq!(vm.stack(), &[Value::Integer(0)]);

    let (result, vm, _) = run_single_result(ValueType::Integer, vec![None]);
    assert_eq!(
        result,
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 0,
        })
    );
    assert!(vm.stack().is_empty());
}

/**
 * Verifies signed zero and NaN bit patterns are preserved as explicit results,
 * while an unwritten floating-point result faults.
 */
#[test]
fn floating_point_zeros_and_nan_are_explicit_and_preserve_bits() {
    let cases = [
        0.0_f64.to_bits(),
        (-0.0_f64).to_bits(),
        0x7ff8_0000_0000_1234,
        0xfff8_0000_0000_5678,
    ];
    for bits in cases {
        let (result, vm, _) = run_single_result(
            ValueType::Float,
            vec![Some(Value::Float(f64::from_bits(bits)))],
        );
        result.expect("explicit floating-point result should complete");
        assert_eq!(float_bits(vm.stack()[0]), bits);
    }

    let (result, vm, _) = run_single_result(ValueType::Float, Vec::new());
    assert_eq!(
        result,
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 0,
        })
    );
    assert!(vm.stack().is_empty());
}

/**
 * Verifies multiple results report missing slots and commit fully initialized
 * mixed-type results in declared order.
 */
#[test]
fn multiple_results_track_each_slot_and_preserve_order() {
    let types = vec![ValueType::Bool, ValueType::Integer, ValueType::Float];
    let program = result_program(types);

    let missing_middle = vec![Some(Value::Bool(true)), None, Some(Value::Float(1.25))];
    let mut host = ScriptedHost::new(vec![ScriptedResult::Completed(missing_middle)]);
    let mut vm = VirtualMachine::new(Arc::clone(&program), VmConfig::default()).unwrap();
    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 1,
        })
    );
    assert!(vm.stack().is_empty());

    let missing_first = vec![None, Some(Value::Integer(0)), Some(Value::Float(-0.0))];
    let mut host = ScriptedHost::new(vec![ScriptedResult::Completed(missing_first)]);
    let mut vm = VirtualMachine::new(Arc::clone(&program), VmConfig::default()).unwrap();
    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 0,
        })
    );

    let several_missing = vec![None, None, Some(Value::Float(0.0))];
    let mut host = ScriptedHost::new(vec![ScriptedResult::Completed(several_missing)]);
    let mut vm = VirtualMachine::new(Arc::clone(&program), VmConfig::default()).unwrap();
    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 0,
        })
    );

    let complete = vec![
        Some(Value::Bool(false)),
        Some(Value::Integer(0)),
        Some(Value::Float(-0.0)),
    ];
    let mut host = ScriptedHost::new(vec![ScriptedResult::Completed(complete)]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();
    let outcome = vm.run_with_host(10, &mut host).unwrap();
    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(
        vm.stack(),
        &[Value::Bool(false), Value::Integer(0), Value::Float(-0.0)]
    );
    assert_eq!(host.initial_results, vec![vec![None, None, None]]);
}

/**
 * Verifies missing initialization is reported before a wrong-type result, as
 * required by the two-phase result validation contract.
 */
#[test]
fn missing_initialization_takes_precedence_over_wrong_type() {
    let program = result_program(vec![ValueType::Integer, ValueType::Bool]);
    let mut host = ScriptedHost::new(vec![ScriptedResult::Completed(vec![
        Some(Value::Bool(false)),
        None,
    ])]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 1,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
}

/**
 * Verifies initialized wrong-type results remain distinguishable from missing
 * initialization.
 */
#[test]
fn incorrect_result_type_is_distinct_from_missing_initialization() {
    let program = result_program(vec![ValueType::Bool]);
    let mut host = ScriptedHost::new(vec![ScriptedResult::Completed(vec![Some(Value::Integer(
        1,
    ))])]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::InvalidHostResultType {
            program_counter: 0,
            function_index: 0,
            result_index: 0,
            expected: ValueType::Bool,
            actual: ValueType::Integer,
        })
    );
    assert!(vm.stack().is_empty());
}

/**
 * Verifies zero-result host functions complete without writing anything.
 */
#[test]
fn zero_result_host_functions_need_no_initialization() {
    let program = result_program(Vec::new());
    let mut host = ScriptedHost::new(vec![ScriptedResult::Completed(Vec::new())]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();
    let outcome = vm.run_with_host(10, &mut host).unwrap();
    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(outcome.executed_instructions, 2);
    assert!(vm.stack().is_empty());
    assert_eq!(host.initial_results, vec![Vec::<Option<Value>>::new()]);
}

/**
 * Verifies missing result initialization preserves stack, locals, and program
 * counter, faults the VM, and is not retried automatically.
 */
#[test]
fn missing_result_fault_is_atomic_and_not_retried() {
    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::PushConstant(1),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(50), Value::Integer(9)],
            1,
            vec![import(
                "custom.missing",
                vec![ValueType::Integer],
                vec![ValueType::Bool],
            )],
        )
        .unwrap(),
    );
    let mut host = ScriptedHost::new(vec![ScriptedResult::Completed(Vec::new())]);
    let mut vm = VirtualMachine::new(
        program,
        VmConfig {
            max_stack_depth: 1,
            max_locals: 1,
        },
    )
    .unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::UninitializedHostResult {
            program_counter: 3,
            function_index: 0,
            result_index: 0,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 3);
    assert_eq!(vm.stack(), &[Value::Integer(9)]);
    assert_eq!(vm.locals(), &[Some(Value::Integer(50))]);
    assert_eq!(host.calls, 1);
    assert_eq!(host.arguments, vec![vec![Value::Integer(9)]]);
    assert_eq!(host.initial_results, vec![vec![None]]);

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::InvalidExecutionState {
            status: VmStatus::Faulted,
        })
    );
    assert_eq!(host.calls, 1);
}

/**
 * Verifies a host-reported failure never commits partial result writes.
 */
#[test]
fn failed_invocation_does_not_commit_partial_results() {
    let program = result_program(vec![ValueType::Bool]);
    let mut host = ScriptedHost::new(vec![ScriptedResult::Failed {
        code: 7,
        results: vec![Some(Value::Bool(true))],
    }]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::HostFailed {
            program_counter: 0,
            function_index: 0,
            error: HostError::new(7),
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());
    assert_eq!(host.initial_results, vec![vec![None]]);
}

/**
 * Verifies the registry-linked path enforces the same initialization contract.
 */
#[test]
fn linked_handler_missing_result_faults_identically() {
    fn returns_nothing(_: &mut (), _: &[Value], _: &mut [Option<Value>]) -> HostOutcome {
        HostOutcome::Completed
    }

    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(7)],
            0,
            vec![import(
                "custom.missing",
                vec![ValueType::Integer],
                vec![ValueType::Bool],
            )],
        )
        .unwrap(),
    );
    let mut registry = HostRegistry::<()>::new();
    registry
        .register(
            "custom.missing",
            HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Bool]),
            returns_nothing,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();

    assert_eq!(
        runtime.run(10, &mut ()),
        Err(VmError::UninitializedHostResult {
            program_counter: 1,
            function_index: 0,
            result_index: 0,
        })
    );
    assert_eq!(runtime.status(), VmStatus::Faulted);
    assert_eq!(runtime.program_counter(), 1);
    assert_eq!(runtime.stack(), &[Value::Integer(7)]);
}
