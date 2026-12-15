//! Isolated allocation instrumentation for host execution.
//!
//! The unsafe `GlobalAlloc` implementation is confined to this test binary; it
//! forwards every operation to the system allocator and only counts activity
//! while an explicit measurement closure is running.

use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    Host, HostError, HostFunctionId, HostOutcome, HostRegistry, StopReason, VirtualMachine,
    VmConfig,
};

/// Counting wrapper around the system allocator.
struct CountingAllocator;

static ENABLED: AtomicBool = AtomicBool::new(false);
static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
static REALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
static DEALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
static ALLOCATED_BYTES: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for CountingAllocator {
    /**
     * Count and forward one allocation.
     */
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if ENABLED.load(Ordering::Relaxed) {
            ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
        }
        unsafe { System.alloc(layout) }
    }

    /**
     * Count and forward one zeroed allocation.
     */
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        if ENABLED.load(Ordering::Relaxed) {
            ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
        }
        unsafe { System.alloc_zeroed(layout) }
    }

    /**
     * Count and forward one deallocation.
     */
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        if ENABLED.load(Ordering::Relaxed) {
            DEALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        }
        unsafe { System.dealloc(pointer, layout) }
    }

    /**
     * Count and forward one reallocation.
     */
    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        if ENABLED.load(Ordering::Relaxed) {
            REALLOCATIONS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(size, Ordering::Relaxed);
        }
        unsafe { System.realloc(pointer, layout, size) }
    }
}

#[global_allocator]
static GLOBAL_ALLOCATOR: CountingAllocator = CountingAllocator;

/// Heap activity observed while one closure ran.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Activity {
    allocations: usize,
    reallocations: usize,
    deallocations: usize,
    allocated_bytes: usize,
}

/**
 * Run one closure with allocation counting enabled.
 */
fn measure<T>(operation: impl FnOnce() -> T) -> (T, Activity) {
    ENABLED.store(false, Ordering::SeqCst);
    ALLOCATIONS.store(0, Ordering::SeqCst);
    REALLOCATIONS.store(0, Ordering::SeqCst);
    DEALLOCATIONS.store(0, Ordering::SeqCst);
    ALLOCATED_BYTES.store(0, Ordering::SeqCst);
    ENABLED.store(true, Ordering::SeqCst);
    let value = operation();
    ENABLED.store(false, Ordering::SeqCst);
    let activity = Activity {
        allocations: ALLOCATIONS.load(Ordering::SeqCst),
        reallocations: REALLOCATIONS.load(Ordering::SeqCst),
        deallocations: DEALLOCATIONS.load(Ordering::SeqCst),
        allocated_bytes: ALLOCATED_BYTES.load(Ordering::SeqCst),
    };
    (value, activity)
}

const ZERO_ACTIVITY: Activity = Activity {
    allocations: 0,
    reallocations: 0,
    deallocations: 0,
    allocated_bytes: 0,
};

/// Application context for allocation-free linked handlers.
#[derive(Default)]
struct LinkedContext {
    calls: usize,
    blocked_attempts: usize,
}

/// Direct host with scalar-only state.
#[derive(Default)]
struct DirectContextHost {
    calls: usize,
}

impl Host for DirectContextHost {
    /**
     * Complete a zero-argument, zero-result invocation without allocating.
     */
    fn invoke(
        &mut self,
        _function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome {
        if !arguments.is_empty() || !results.is_empty() {
            return HostOutcome::Failed(HostError::new(1));
        }
        self.calls += 1;
        HostOutcome::Completed
    }
}

/// Direct host with multiple arguments and results and scalar-only state.
#[derive(Default)]
struct DirectCombineHost {
    calls: usize,
}

impl Host for DirectCombineHost {
    /**
     * Combine three arguments into two results without allocating.
     */
    fn invoke(
        &mut self,
        _function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome {
        let [
            Value::Integer(left),
            Value::Bool(flag),
            Value::Integer(right),
        ] = arguments
        else {
            return HostOutcome::Failed(HostError::new(7));
        };
        let [sum, inverted] = results else {
            return HostOutcome::Failed(HostError::new(8));
        };
        self.calls += 1;
        *sum = Some(Value::Integer(left + right));
        *inverted = Some(Value::Bool(!flag));
        HostOutcome::Completed
    }
}

/**
 * Zero-argument, zero-result registry handler.
 */
fn linked_noop(
    context: &mut LinkedContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    if !arguments.is_empty() || !results.is_empty() {
        return HostOutcome::Failed(HostError::new(2));
    }
    context.calls += 1;
    HostOutcome::Completed
}

/**
 * Mixed three-argument, two-result registry handler.
 */
fn linked_combine(
    context: &mut LinkedContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    let [
        Value::Integer(left),
        Value::Bool(flag),
        Value::Integer(right),
    ] = arguments
    else {
        return HostOutcome::Failed(HostError::new(3));
    };
    if results.len() != 2 {
        return HostOutcome::Failed(HostError::new(4));
    }
    context.calls += 1;
    results[0] = Some(Value::Integer(left + right));
    results[1] = Some(Value::Bool(!flag));
    HostOutcome::Completed
}

/**
 * Registry handler that writes a partial result and reports backpressure.
 */
fn linked_block(
    context: &mut LinkedContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    let [Value::Integer(value)] = arguments else {
        return HostOutcome::Failed(HostError::new(5));
    };
    let [result] = results else {
        return HostOutcome::Failed(HostError::new(6));
    };
    context.blocked_attempts += 1;
    *result = Some(Value::Integer(*value));
    HostOutcome::WouldBlock
}

/**
 * Build an ordinary bytecode program exercising mixed non-host instructions.
 */
fn ordinary_program() -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::LoadLocal(0),
                Instruction::JumpIfFalse(6),
                Instruction::Nop,
                Instruction::PushConstant(1),
                Instruction::StoreLocal(1),
                Instruction::LoadLocal(1),
                Instruction::Jump(9),
                Instruction::Halt,
            ],
            vec![Value::Bool(true), Value::Integer(9)],
            2,
            Vec::new(),
        )
        .unwrap(),
    )
}

/**
 * Build a program with a fixed number of repeated zero-argument calls.
 */
fn repeated_noop_program() -> Arc<Program> {
    let mut instructions = vec![Instruction::CallHost(0); 16];
    instructions.push(Instruction::Halt);
    Arc::new(
        Program::new_with_host_imports(
            instructions,
            Vec::new(),
            0,
            vec![HostImport::new(
                "application.noop",
                HostFunctionSignature::new(Vec::new(), Vec::new()),
            )],
        )
        .unwrap(),
    )
}

/**
 * Build a program with repeated mixed three-argument, two-result calls.
 */
fn repeated_combine_program() -> Arc<Program> {
    let mut builder = Program::builder();
    let left = builder.add_constant(Value::Integer(3)).unwrap();
    let flag = builder.add_constant(Value::Bool(true)).unwrap();
    let right = builder.add_constant(Value::Integer(4)).unwrap();
    builder
        .add_host_import(
            "application.combine",
            HostFunctionSignature::new(
                vec![ValueType::Integer, ValueType::Bool, ValueType::Integer],
                vec![ValueType::Integer, ValueType::Bool],
            ),
        )
        .unwrap();
    for _ in 0..8 {
        builder.push(Instruction::PushConstant(left)).unwrap();
        builder.push(Instruction::PushConstant(flag)).unwrap();
        builder.push(Instruction::PushConstant(right)).unwrap();
        builder.push_host_call(0).unwrap();
    }
    builder.push(Instruction::Halt).unwrap();
    Arc::new(builder.build().unwrap())
}

/**
 * Build a one-call program whose handler always reports backpressure.
 */
fn blocking_program() -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(5)],
            0,
            vec![HostImport::new(
                "application.block",
                HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]),
            )],
        )
        .unwrap(),
    )
}

/**
 * Verifies execution and reset paths perform no heap activity after setup and
 * reports measured configuration-time allocation counts separately.
 */
#[test]
fn execution_and_reset_are_allocation_free_after_initialization() {
    // Build all fixtures before measurement is enabled.
    let mut ordinary_vm = VirtualMachine::new(
        ordinary_program(),
        VmConfig {
            max_stack_depth: 4,
            max_locals: 2,
        },
    )
    .unwrap();
    ordinary_vm.run(20).unwrap();

    let direct_program = repeated_noop_program();
    let mut direct_vm = VirtualMachine::new(
        Arc::clone(&direct_program),
        VmConfig {
            max_stack_depth: 1,
            max_locals: 0,
        },
    )
    .unwrap();
    let mut direct_host = DirectContextHost::default();
    direct_vm.run_with_host(32, &mut direct_host).unwrap();

    let mut noop_registry = HostRegistry::<LinkedContext>::new();
    noop_registry
        .register(
            "application.noop",
            HostFunctionSignature::new(Vec::new(), Vec::new()),
            linked_noop,
        )
        .unwrap();
    let noop_linked = noop_registry.link(&direct_program).unwrap();
    let mut linked_noop_vm = noop_linked
        .virtual_machine(VmConfig {
            max_stack_depth: 1,
            max_locals: 0,
        })
        .unwrap();
    let mut linked_noop_context = LinkedContext::default();
    linked_noop_vm.run(32, &mut linked_noop_context).unwrap();

    let combine_program = repeated_combine_program();
    let mut direct_combine_vm = VirtualMachine::new(
        Arc::clone(&combine_program),
        VmConfig {
            max_stack_depth: 32,
            max_locals: 0,
        },
    )
    .unwrap();
    let mut direct_combine_host = DirectCombineHost::default();
    direct_combine_vm
        .run_with_host(64, &mut direct_combine_host)
        .unwrap();
    let mut combine_registry = HostRegistry::<LinkedContext>::new();
    combine_registry
        .register(
            "application.combine",
            HostFunctionSignature::new(
                vec![ValueType::Integer, ValueType::Bool, ValueType::Integer],
                vec![ValueType::Integer, ValueType::Bool],
            ),
            linked_combine,
        )
        .unwrap();
    let combine_linked = combine_registry.link(&combine_program).unwrap();
    let mut combine_vm = combine_linked
        .virtual_machine(VmConfig {
            max_stack_depth: 32,
            max_locals: 0,
        })
        .unwrap();
    let mut combine_context = LinkedContext::default();
    combine_vm.run(64, &mut combine_context).unwrap();

    let block_program = blocking_program();
    let mut block_registry = HostRegistry::<LinkedContext>::new();
    block_registry
        .register(
            "application.block",
            HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]),
            linked_block,
        )
        .unwrap();
    let block_linked = block_registry.link(&block_program).unwrap();
    let mut block_vm = block_linked
        .virtual_machine(VmConfig {
            max_stack_depth: 1,
            max_locals: 0,
        })
        .unwrap();
    let mut block_context = LinkedContext::default();
    assert_eq!(
        block_vm.run(10, &mut block_context).unwrap().reason,
        StopReason::HostWouldBlock
    );

    // Measure execution-only paths.
    let ((), ordinary_activity) = measure(|| {
        for _ in 0..64 {
            ordinary_vm.reset();
            let outcome = black_box(ordinary_vm.run(20).unwrap());
            assert_eq!(outcome.reason, StopReason::Halted);
        }
    });
    let ((), direct_activity) = measure(|| {
        for _ in 0..64 {
            direct_vm.reset();
            let outcome = black_box(direct_vm.run_with_host(32, &mut direct_host).unwrap());
            assert_eq!(outcome.reason, StopReason::Halted);
        }
    });
    let ((), linked_noop_activity) = measure(|| {
        for _ in 0..64 {
            linked_noop_vm.reset();
            let outcome = black_box(linked_noop_vm.run(32, &mut linked_noop_context).unwrap());
            assert_eq!(outcome.reason, StopReason::Halted);
        }
    });
    let ((), linked_combine_activity) = measure(|| {
        for _ in 0..64 {
            combine_vm.reset();
            let outcome = black_box(combine_vm.run(64, &mut combine_context).unwrap());
            assert_eq!(outcome.reason, StopReason::Halted);
        }
    });
    let ((), direct_combine_activity) = measure(|| {
        for _ in 0..64 {
            direct_combine_vm.reset();
            let outcome = black_box(
                direct_combine_vm
                    .run_with_host(64, &mut direct_combine_host)
                    .unwrap(),
            );
            assert_eq!(outcome.reason, StopReason::Halted);
        }
    });
    let ((), linked_would_block_activity) = measure(|| {
        for _ in 0..64 {
            block_vm.reset();
            let outcome = black_box(block_vm.run(10, &mut block_context).unwrap());
            assert_eq!(outcome.reason, StopReason::HostWouldBlock);
            assert_eq!(outcome.executed_instructions, 1);
            black_box(block_vm.stack());
        }
    });

    assert_eq!(
        ordinary_activity, ZERO_ACTIVITY,
        "ordinary instruction execution"
    );
    assert_eq!(direct_activity, ZERO_ACTIVITY, "direct host execution");
    assert_eq!(linked_noop_activity, ZERO_ACTIVITY, "linked host execution");
    assert_eq!(
        linked_combine_activity, ZERO_ACTIVITY,
        "multiresult linked host execution"
    );
    assert_eq!(
        direct_combine_activity, ZERO_ACTIVITY,
        "multiresult direct host execution"
    );
    assert_eq!(
        linked_would_block_activity, ZERO_ACTIVITY,
        "linked WouldBlock execution"
    );

    // Measure configuration-time allocation categories separately.
    let noop_signature = HostFunctionSignature::new(Vec::new(), Vec::new());
    let ((), registration_activity) = measure(|| {
        let mut fresh = HostRegistry::<LinkedContext>::new();
        fresh
            .register("allocation.host", noop_signature.clone(), linked_noop)
            .unwrap();
        black_box(fresh.len());
    });
    let config_program = Arc::new(
        Program::new_with_host_imports(
            vec![Instruction::Halt],
            Vec::new(),
            0,
            vec![HostImport::new(
                "allocation.host",
                HostFunctionSignature::new(Vec::new(), Vec::new()),
            )],
        )
        .unwrap(),
    );
    let mut link_registry = HostRegistry::<LinkedContext>::new();
    link_registry
        .register("allocation.host", noop_signature.clone(), linked_noop)
        .unwrap();
    let ((), linking_activity) = measure(|| {
        let linked = link_registry.link(&config_program).unwrap();
        black_box(linked.import_count());
    });
    let init_program = Arc::new(
        Program::new_with_host_imports(
            vec![Instruction::Halt],
            Vec::new(),
            0,
            vec![HostImport::new(
                "allocation.result",
                HostFunctionSignature::new(Vec::new(), vec![ValueType::Bool]),
            )],
        )
        .unwrap(),
    );
    let ((), vm_init_activity) = measure(|| {
        let vm = VirtualMachine::new(
            Arc::clone(&init_program),
            VmConfig {
                max_stack_depth: 1,
                max_locals: 0,
            },
        )
        .unwrap();
        black_box(vm.program_counter());
    });

    println!(
        "allocation activity: ordinary={ordinary_activity:?}, direct_host={direct_activity:?}, direct_combine={direct_combine_activity:?}, linked_noop={linked_noop_activity:?}, linked_combine={linked_combine_activity:?}, linked_would_block={linked_would_block_activity:?}"
    );
    println!(
        "configuration allocation activity: registration={registration_activity:?}, linking={linking_activity:?}, vm_init={vm_init_activity:?}"
    );
}
