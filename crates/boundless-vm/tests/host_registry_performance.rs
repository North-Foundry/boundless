use std::hint::black_box;
use std::sync::Arc;
use std::time::Instant;

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    Host, HostFunctionId, HostHandler, HostOutcome, HostRegistry, LinkedHost, LinkedVirtualMachine,
    StopReason, VirtualMachine, VmConfig,
};

const ROUNDS: usize = 7;
const WARMUP: usize = 100;
const OPS_PER_ROUND: usize = 500;
const CALLS_PER_PROGRAM: usize = 4096;
const LINK_IMPORTS: usize = 128;

/**
 * Direct host with a zero-argument, zero-result entry point.
 */
struct DirectNoop;

impl Host for DirectNoop {
    /**
     * Complete one direct call without writing results.
     */
    fn invoke(
        &mut self,
        _function: HostFunctionId,
        _arguments: &[Value],
        _results: &mut [Option<Value>],
    ) -> HostOutcome {
        HostOutcome::Completed
    }
}

/**
 * Direct host implementing a mixed-type signature.
 */
struct DirectMixed;

impl Host for DirectMixed {
    /**
     * Copy argument values into ordered results for the typed workload.
     */
    fn invoke(
        &mut self,
        _function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome {
        let [Value::Bool(_), Value::Integer(integer), Value::Float(float)] = arguments else {
            return HostOutcome::Failed(boundless_vm::HostError::new(1));
        };
        results[0] = Some(Value::Float(*float));
        results[1] = Some(Value::Integer(*integer));
        HostOutcome::Completed
    }
}

/**
 * Registered zero-argument, zero-result handler.
 */
fn linked_noop(
    _context: &mut (),
    _arguments: &[Value],
    _results: &mut [Option<Value>],
) -> HostOutcome {
    HostOutcome::Completed
}

/**
 * Registered mixed-type handler.
 */
fn linked_mixed(
    _context: &mut (),
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    let [Value::Bool(_), Value::Integer(integer), Value::Float(float)] = arguments else {
        return HostOutcome::Failed(boundless_vm::HostError::new(2));
    };
    results[0] = Some(Value::Float(*float));
    results[1] = Some(Value::Integer(*integer));
    HostOutcome::Completed
}

/**
 * Registered handler that always reports backpressure.
 */
fn linked_would_block(
    _context: &mut (),
    _arguments: &[Value],
    _results: &mut [Option<Value>],
) -> HostOutcome {
    HostOutcome::WouldBlock
}

/**
 * Build a release benchmark program of repeated instructions followed by halt.
 */
fn nop_program(instruction_count: usize) -> Arc<Program> {
    let mut builder = Program::builder();
    for _ in 0..instruction_count {
        builder.push(Instruction::Nop).unwrap();
    }
    builder.push(Instruction::Halt).unwrap();
    Arc::new(builder.build().unwrap())
}

/**
 * Build either the zero-argument or the mixed three-argument host program.
 */
fn host_program(mixed: bool) -> Arc<Program> {
    let mut builder = Program::builder();
    let (parameters, returns) = if mixed {
        (
            vec![ValueType::Bool, ValueType::Integer, ValueType::Float],
            vec![ValueType::Float, ValueType::Integer],
        )
    } else {
        (Vec::new(), Vec::new())
    };
    builder
        .add_host_import(
            "benchmark.host",
            HostFunctionSignature::new(parameters, returns),
        )
        .unwrap();

    if mixed {
        let bool_constant = builder.add_constant(Value::Bool(true)).unwrap();
        let integer_constant = builder.add_constant(Value::Integer(7)).unwrap();
        let float_constant = builder.add_constant(Value::Float(1.25)).unwrap();
        for _ in 0..CALLS_PER_PROGRAM {
            builder
                .push(Instruction::PushConstant(bool_constant))
                .unwrap();
            builder
                .push(Instruction::PushConstant(integer_constant))
                .unwrap();
            builder
                .push(Instruction::PushConstant(float_constant))
                .unwrap();
            builder.push_host_call(0).unwrap();
        }
    } else {
        for _ in 0..CALLS_PER_PROGRAM {
            builder.push_host_call(0).unwrap();
        }
    }
    builder.push(Instruction::Halt).unwrap();
    Arc::new(builder.build().unwrap())
}

/**
 * Build a single-call program that stops on the first backpressure outcome.
 */
fn would_block_program() -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![Instruction::CallHost(0), Instruction::Halt],
            Vec::new(),
            0,
            vec![HostImport::new(
                "benchmark.block",
                HostFunctionSignature::new(Vec::new(), Vec::new()),
            )],
        )
        .unwrap(),
    )
}

/**
 * Build a program importing many registered functions for link timing.
 */
fn linking_program() -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![Instruction::Halt],
            Vec::new(),
            0,
            (0..LINK_IMPORTS)
                .map(|index| {
                    HostImport::new(
                        format!("benchmark.linked_{index}"),
                        HostFunctionSignature::new(Vec::new(), Vec::new()),
                    )
                })
                .collect(),
        )
        .unwrap(),
    )
}

/**
 * Print a mean and population standard deviation across timing rounds.
 */
fn print_statistics(label: &str, samples_ns: &[f64]) {
    let mean = samples_ns.iter().sum::<f64>() / samples_ns.len() as f64;
    let variance = samples_ns
        .iter()
        .map(|sample| (sample - mean).powi(2))
        .sum::<f64>()
        / samples_ns.len() as f64;
    let deviation = variance.sqrt();
    println!(
        "{label}: mean={mean:.3} ns, stddev={deviation:.3} ns ({:.2}%), throughput={:.0} ops/s",
        if mean == 0.0 {
            0.0
        } else {
            deviation / mean * 100.0
        },
        1e9 / mean
    );
}

/**
 * Measure invocation latency across repeated reset-and-run cycles.
 */
fn measure_invocations<F: FnMut()>(mut operation: F) -> Vec<f64> {
    for _ in 0..WARMUP {
        operation();
    }
    let mut samples = Vec::with_capacity(ROUNDS);
    for _ in 0..ROUNDS {
        let start = Instant::now();
        for _ in 0..OPS_PER_ROUND {
            operation();
        }
        samples.push(start.elapsed().as_secs_f64() * 1e9 / OPS_PER_ROUND as f64);
    }
    samples
}

/**
 * Verify the linked dispatch representation remains compact and keeps one
 * resolved pointer per import without duplicating the shared program.
 */
#[test]
fn linked_dispatch_table_layout_is_bounded() {
    let program = linking_program();
    let mut registry = HostRegistry::<()>::new();
    for index in 0..LINK_IMPORTS {
        registry
            .register(
                format!("benchmark.linked_{index}"),
                HostFunctionSignature::new(Vec::new(), Vec::new()),
                linked_noop,
            )
            .unwrap();
    }
    let linked = registry.link(&program).unwrap();
    assert_eq!(linked.import_count(), LINK_IMPORTS);
    assert_eq!(linked.import_count(), program.host_imports().len());
    assert!(std::ptr::eq(linked.program(), program.as_ref()));

    let linked_host_size = std::mem::size_of::<LinkedHost<()>>();
    let handler_size = std::mem::size_of::<HostHandler<()>>();
    let handler_storage = linked.import_count() * handler_size;
    assert!(handler_storage >= LINK_IMPORTS * std::mem::size_of::<usize>());
    assert!(linked_host_size <= 4 * std::mem::size_of::<usize>());

    let wrapper_size = std::mem::size_of::<LinkedVirtualMachine<'static, ()>>();
    let vm_size = std::mem::size_of::<VirtualMachine>();
    assert!(wrapper_size >= vm_size);
}

/**
 * Reproducible release-mode performance profile for non-host instructions,
 * direct hosts, linked dispatch, multi-argument calls, backpressure, and
 * configuration work. Run with:
 * `cargo test -p boundless-vm --release --test host_registry_performance -- --ignored --nocapture`.
 */
#[test]
#[ignore = "release-mode timing profile; run explicitly with --release --ignored --nocapture"]
fn linked_dispatch_release_performance_profile() {
    println!(
        "warmup_ops={WARMUP}, measured_ops_per_round={OPS_PER_ROUND}, rounds={ROUNDS}, calls_per_host_program={CALLS_PER_PROGRAM}, link_imports={LINK_IMPORTS}"
    );

    let nop_instruction_count = 4096;
    let nop_program = nop_program(nop_instruction_count);
    let mut nop_vm = VirtualMachine::new(
        nop_program,
        VmConfig {
            max_stack_depth: 64,
            max_locals: 0,
        },
    )
    .unwrap();
    let nop_samples = measure_invocations(|| {
        nop_vm.reset();
        let outcome = nop_vm.run(nop_instruction_count + 1).unwrap();
        assert_eq!(outcome.reason, StopReason::Halted);
        black_box(outcome);
    });
    print_statistics("non-host 4096 Nop + Halt invocation", &nop_samples);
    let nop_mean = nop_samples.iter().sum::<f64>() / nop_samples.len() as f64;
    println!(
        "non-host per-instruction latency: {:.3} ns/instruction",
        nop_mean / (nop_instruction_count + 1) as f64
    );

    let mut registry = HostRegistry::<()>::new();
    let noop_signature = HostFunctionSignature::new(Vec::new(), Vec::new());
    registry
        .register("benchmark.host", noop_signature.clone(), linked_noop)
        .unwrap();
    let noop_program = host_program(false);
    let noop_linked = registry.link(&noop_program).unwrap();
    let mut direct_noop_vm = VirtualMachine::new(
        Arc::clone(&noop_program),
        VmConfig {
            max_stack_depth: 10_000,
            max_locals: 0,
        },
    )
    .unwrap();
    let mut direct_noop_host = DirectNoop;
    let direct_noop_instrs = CALLS_PER_PROGRAM + 1;
    let direct_noop_samples = measure_invocations(|| {
        direct_noop_vm.reset();
        let outcome = direct_noop_vm
            .run_with_host(direct_noop_instrs, &mut direct_noop_host)
            .unwrap();
        assert_eq!(outcome.reason, StopReason::Halted);
        black_box(outcome);
    });
    print_statistics(
        "direct 0-arg/0-result host invocation",
        &direct_noop_samples,
    );
    let direct_noop_call_mean = direct_noop_samples.iter().sum::<f64>()
        / direct_noop_samples.len() as f64
        / CALLS_PER_PROGRAM as f64;
    println!("direct 0-arg/0-result host per-call latency: {direct_noop_call_mean:.3} ns/call");

    let mut linked_noop_vm = noop_linked
        .virtual_machine(VmConfig {
            max_stack_depth: 10_000,
            max_locals: 0,
        })
        .unwrap();
    let mut linked_context = ();
    let linked_noop_samples = measure_invocations(|| {
        linked_noop_vm.reset();
        let outcome = linked_noop_vm
            .run(direct_noop_instrs, &mut linked_context)
            .unwrap();
        assert_eq!(outcome.reason, StopReason::Halted);
        black_box(outcome);
    });
    print_statistics(
        "linked 0-arg/0-result host invocation",
        &linked_noop_samples,
    );
    let linked_noop_call_mean = linked_noop_samples.iter().sum::<f64>()
        / linked_noop_samples.len() as f64
        / CALLS_PER_PROGRAM as f64;
    println!(
        "linked 0-arg/0-result host per-call latency: {linked_noop_call_mean:.3} ns/call (ratio to direct: {:.3}x)",
        linked_noop_call_mean / direct_noop_call_mean
    );

    let mixed_signature = HostFunctionSignature::new(
        vec![ValueType::Bool, ValueType::Integer, ValueType::Float],
        vec![ValueType::Float, ValueType::Integer],
    );
    let mut mixed_registry = HostRegistry::<()>::new();
    mixed_registry
        .register("benchmark.host", mixed_signature, linked_mixed)
        .unwrap();
    let mixed_program = host_program(true);
    let mixed_linked = mixed_registry.link(&mixed_program).unwrap();
    let mixed_instrs = CALLS_PER_PROGRAM * 4 + 1;
    let mut direct_mixed_vm = VirtualMachine::new(
        Arc::clone(&mixed_program),
        VmConfig {
            max_stack_depth: 10_000,
            max_locals: 0,
        },
    )
    .unwrap();
    let mut direct_mixed_host = DirectMixed;
    let direct_mixed_samples = measure_invocations(|| {
        direct_mixed_vm.reset();
        let outcome = direct_mixed_vm
            .run_with_host(mixed_instrs, &mut direct_mixed_host)
            .unwrap();
        assert_eq!(outcome.reason, StopReason::Halted);
        black_box(outcome);
    });
    print_statistics(
        "direct 3-arg/2-result host invocation",
        &direct_mixed_samples,
    );
    let direct_mixed_call_mean = direct_mixed_samples.iter().sum::<f64>()
        / direct_mixed_samples.len() as f64
        / CALLS_PER_PROGRAM as f64;

    let mut mixed_vm = mixed_linked
        .virtual_machine(VmConfig {
            max_stack_depth: 10_000,
            max_locals: 0,
        })
        .unwrap();
    let mut mixed_context = ();
    let mixed_samples = measure_invocations(|| {
        mixed_vm.reset();
        let outcome = mixed_vm.run(mixed_instrs, &mut mixed_context).unwrap();
        assert_eq!(outcome.reason, StopReason::Halted);
        black_box(outcome);
    });
    print_statistics("linked 3-arg/2-result host invocation", &mixed_samples);
    let linked_mixed_call_mean =
        mixed_samples.iter().sum::<f64>() / mixed_samples.len() as f64 / CALLS_PER_PROGRAM as f64;
    println!(
        "linked 3-arg/2-result per-call latency: {linked_mixed_call_mean:.3} ns/call (ratio to direct: {:.3}x)",
        linked_mixed_call_mean / direct_mixed_call_mean
    );

    let would_block = would_block_program();
    let mut block_registry = HostRegistry::<()>::new();
    block_registry
        .register(
            "benchmark.block",
            HostFunctionSignature::new(Vec::new(), Vec::new()),
            linked_would_block,
        )
        .unwrap();
    let block_linked = block_registry.link(&would_block).unwrap();
    let mut block_vm = block_linked.virtual_machine(VmConfig::default()).unwrap();
    let mut block_context = ();
    let block_samples = measure_invocations(|| {
        block_vm.reset();
        let outcome = block_vm.run(10, &mut block_context).unwrap();
        assert_eq!(outcome.reason, StopReason::HostWouldBlock);
        assert_eq!(outcome.executed_instructions, 0);
        black_box(outcome);
    });
    print_statistics(
        "linked WouldBlock attempt (reset + blocked call)",
        &block_samples,
    );

    let registrations = 1024;
    let names: Vec<String> = (0..registrations)
        .map(|index| format!("benchmark.registered_{index}"))
        .collect();
    let mut registration_samples = Vec::with_capacity(ROUNDS);
    for _ in 0..ROUNDS {
        let start = Instant::now();
        let mut fresh = HostRegistry::<()>::new();
        for name in &names {
            fresh
                .register(name.clone(), noop_signature.clone(), linked_noop)
                .unwrap();
        }
        registration_samples.push(start.elapsed().as_secs_f64() * 1e9 / registrations as f64);
        black_box(fresh.len());
    }
    print_statistics("host registration", &registration_samples);

    let linking_program = linking_program();
    let mut link_registry = HostRegistry::<()>::new();
    for index in 0..LINK_IMPORTS {
        link_registry
            .register(
                format!("benchmark.linked_{index}"),
                HostFunctionSignature::new(Vec::new(), Vec::new()),
                linked_noop,
            )
            .unwrap();
    }
    let link_samples = measure_invocations(|| {
        let linked = link_registry.link(&linking_program).unwrap();
        assert_eq!(linked.import_count(), LINK_IMPORTS);
        black_box(linked.import_count());
    });
    print_statistics("host linking (128 imports)", &link_samples);
    let link_mean = link_samples.iter().sum::<f64>() / link_samples.len() as f64;
    println!(
        "host linking per import: {:.3} ns/import",
        link_mean / LINK_IMPORTS as f64
    );

    let linked_host_size = std::mem::size_of::<LinkedHost<()>>();
    let handler_size = std::mem::size_of::<HostHandler<()>>();
    let handler_storage = LINK_IMPORTS * handler_size;
    let wrapper_size = std::mem::size_of::<LinkedVirtualMachine<'static, ()>>();
    let vm_size = std::mem::size_of::<VirtualMachine>();
    println!(
        "value/instruction/VM memory layout: Value={}/{} bytes, Option<Value>={}/{} bytes, Instruction={}/{} bytes, VirtualMachine={}/{} bytes (size/align)",
        std::mem::size_of::<Value>(),
        std::mem::align_of::<Value>(),
        std::mem::size_of::<Option<Value>>(),
        std::mem::align_of::<Option<Value>>(),
        std::mem::size_of::<Instruction>(),
        std::mem::align_of::<Instruction>(),
        vm_size,
        std::mem::align_of::<VirtualMachine>(),
    );
    println!(
        "linked dispatch memory: LinkedHost<()>={linked_host_size} bytes + handler vector={handler_storage} bytes for {LINK_IMPORTS} imports ({} bytes/handler), shared Program not duplicated",
        handler_size
    );
    println!(
        "linked VM wrapper memory: LinkedVirtualMachine<()>={wrapper_size} bytes, VirtualMachine={vm_size} bytes, wrapper stack difference={} bytes; VM heap layout unchanged",
        wrapper_size.saturating_sub(vm_size)
    );
}
