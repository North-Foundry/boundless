//! Boundless state allocation and memory benchmark.
//!
//! Measures per-operation allocation calls and bytes plus retained, peak and
//! cleanup memory behavior for registries, observers and slow observers. The
//! executable installs the shared counting allocator; no instrumentation is
//! linked into the production crate.

use std::hint::black_box;

use boundless_benchmark::external::{
    ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
    MEASUREMENT_METHODOLOGY_VERSION,
};
use boundless_benchmark::measurement::SamplingPlan;
use boundless_benchmark::measurement::allocations::{
    AllocationTracker, CountingAllocator, measure_operation_snapshot, sample_allocations,
};
use boundless_benchmark::metric::{
    MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
    MetricSummary, MetricTolerance, MetricUnit, MetricValue,
};
use boundless_state::{Handle, Registry};

/// Allocation instrumentation installed only by this benchmark executable.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Stable identifier used by requests and metric comparability metadata.
const BENCHMARK_ID: &str = "boundless-state:memory";

/// Crate-owned state memory benchmark.
struct MemoryBenchmark;

impl ExternalBenchmark for MemoryBenchmark {
    /** Return the identity of the state memory benchmark. */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: BENCHMARK_ID.into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Allocations, MetricMode::Memory],
        }
    }

    /** Run only the requested measurement families. */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let mut metrics = Vec::new();
        let plan = SamplingPlan::from_settings(&request.settings);
        if request.modes.contains(&MetricMode::Memory) {
            registry_memory_workloads(&mut metrics);
            observer_memory_workloads(&mut metrics);
        }
        if request.modes.contains(&MetricMode::Allocations) {
            allocation_workloads(&mut metrics, &plan);
        }
        ExternalResult::passed(&self.identity(), metrics).expect("valid memory metrics")
    }
}

/**
 * Record a deterministic observation and the fixture that produced it.
 */
fn record(
    metrics: &mut Vec<MetricValue>,
    id: &str,
    name: &str,
    value: f64,
    unit: MetricUnit,
    mode: MetricMode,
    parameters: &[(&str, usize)],
) {
    let mut comparability = MetricComparability::new(
        BENCHMARK_ID,
        1,
        1,
        MEASUREMENT_METHODOLOGY_VERSION,
        mode,
        MetricAggregation::Single,
    )
    .deterministic();
    for (key, value) in parameters {
        comparability = comparability.with_parameter(*key, value.to_string());
    }
    let definition = MetricDefinition::new(
        id,
        name,
        unit,
        MetricDirection::LowerIsBetter,
        MetricTolerance::exact(),
        comparability,
    )
    .expect("valid metric definition");
    let summary = MetricSummary::from_value(value).expect("finite metric value");
    metrics.push(MetricValue::new(definition, summary).expect("valid metric value"));
}

/**
 * Record allocation requests and requested bytes per operation.
 */
fn record_allocations(
    metrics: &mut Vec<MetricValue>,
    id: &str,
    name: &str,
    calls: f64,
    bytes: f64,
    parameters: &[(&str, usize)],
) {
    record(
        metrics,
        &format!("{id}_calls"),
        &format!("{name}: allocation calls per operation"),
        calls,
        MetricUnit::Count,
        MetricMode::Allocations,
        parameters,
    );
    record(
        metrics,
        &format!("{id}_bytes"),
        &format!("{name}: requested bytes per operation"),
        bytes,
        MetricUnit::Bytes,
        MetricMode::Allocations,
        parameters,
    );
}

/**
 * Warm an operation, then count its requests over a fixed number of calls.
 */
fn measure_allocations(
    plan: &SamplingPlan,
    iterations: u64,
    operation: impl FnMut(),
) -> (f64, f64) {
    let snapshot = sample_allocations(plan.warmup_operations, iterations, operation)
        .expect("valid allocation plan");
    (
        snapshot.allocations_per_operation(iterations),
        snapshot.bytes_per_operation(iterations),
    )
}

/**
 * Measure retained, peak, and post-removal bytes for numeric and string leaves.
 */
fn registry_memory_workloads(metrics: &mut Vec<MetricValue>) {
    for (leaf_count, label, initial) in [
        (10_000_usize, "f64", None),
        (1_000, "string", Some("state-value-0000-padding-padding")),
    ] {
        let (retained, peak, after_remove) = {
            let tracker = AllocationTracker::start();
            let registry = Registry::new();
            for index in 0..leaf_count {
                let path = format!("/mem/leaf{index}");
                match initial {
                    Some(template) => {
                        black_box(
                            registry
                                .register(&path, template.replace("0000", &format!("{index:04}")))
                                .unwrap(),
                        );
                    }
                    None => {
                        black_box(registry.register(&path, index as f64).unwrap());
                    }
                }
            }
            let snapshot = tracker.snapshot();
            registry.remove("/mem").unwrap();
            let after_remove = tracker.snapshot().current_bytes;
            drop(registry);
            assert_eq!(
                tracker.snapshot().current_bytes,
                0,
                "{label} registry retained memory after drop"
            );
            (snapshot.current_bytes, snapshot.peak_bytes, after_remove)
        };
        let parameters = [("leaves", leaf_count)];
        for (suffix, description, value) in [
            ("live", "live bytes", retained as f64),
            ("peak", "peak bytes", peak as f64),
            (
                "after_remove",
                "live bytes after removal",
                after_remove as f64,
            ),
        ] {
            record(
                metrics,
                &format!("registry_{label}_{suffix}"),
                &format!("{leaf_count} {label} leaves: {description}"),
                value,
                MetricUnit::Bytes,
                MetricMode::Memory,
                &parameters,
            );
        }
    }
}

/**
 * Measure observer retention and verify the slow observer memory plateau.
 */
fn observer_memory_workloads(metrics: &mut Vec<MetricValue>) {
    let (observers_live, observers_peak, after_drop, growth, plateau_peak) = {
        let tracker = AllocationTracker::start();
        let registry = Registry::new();
        for index in 0..10_000 {
            black_box(
                registry
                    .register(&format!("/observed/leaf{index}"), index as f64)
                    .unwrap(),
            );
        }
        let observer_baseline = tracker.mark_baseline();
        let observers: Vec<_> = (0..16).map(|_| registry.observer()).collect();
        for observer in &observers {
            black_box(observer.observe(&["/observed".into()]).unwrap());
        }
        let observer_snapshot = tracker.snapshot_since(&observer_baseline);
        drop(observers);
        let after_drop = tracker.snapshot_since(&observer_baseline).current_bytes;
        assert_eq!(after_drop, 0, "dropped observers retained memory");

        let churn_registry = Registry::new();
        let handles: Vec<Handle<f64>> = (0..1_000)
            .map(|index| {
                churn_registry
                    .register(&format!("/churn/leaf{index}"), 0.0_f64)
                    .unwrap()
            })
            .collect();
        let observer = churn_registry.observer();
        observer.observe(&["/churn".into()]).unwrap();
        for iteration in 1..=16_u64 {
            let mut transaction = churn_registry.transaction();
            for handle in &handles[..16] {
                transaction.set(handle, iteration as f64).unwrap();
            }
            transaction.commit().unwrap();
            black_box(observer.poll().unwrap());
        }
        let plateau_baseline = tracker.mark_baseline();
        for round in 1..=500_u64 {
            let mut transaction = churn_registry.transaction();
            for (offset, handle) in handles[..16].iter().enumerate() {
                transaction
                    .set(handle, (round * 16 + offset as u64) as f64)
                    .unwrap();
            }
            transaction.commit().unwrap();
            black_box(observer.poll().unwrap());
        }
        let plateau = tracker.snapshot_since(&plateau_baseline);
        assert_eq!(
            plateau.current_bytes, 0,
            "slow observer memory did not plateau"
        );
        drop(observer);
        drop(handles);
        drop(churn_registry);
        drop(registry);
        assert_eq!(
            tracker.snapshot().current_bytes,
            0,
            "observer benchmark retained memory"
        );
        (
            observer_snapshot.current_bytes,
            observer_snapshot.peak_bytes,
            after_drop,
            plateau.current_bytes,
            plateau.peak_bytes,
        )
    };
    for (id, name, value) in [
        (
            "observers_live",
            "16 observers over 10000 leaves: live bytes",
            observers_live as f64,
        ),
        (
            "observers_peak",
            "16 observers over 10000 leaves: peak bytes",
            observers_peak as f64,
        ),
        (
            "observers_after_drop",
            "16 observers: live bytes after drop",
            after_drop as f64,
        ),
    ] {
        record(
            metrics,
            id,
            name,
            value,
            MetricUnit::Bytes,
            MetricMode::Memory,
            &[("leaves", 10_000), ("observers", 16)],
        );
    }
    for (id, name, value) in [
        (
            "slow_observer_growth",
            "Slow observer: live byte growth",
            growth as f64,
        ),
        (
            "slow_observer_peak",
            "Slow observer: peak byte growth",
            plateau_peak as f64,
        ),
    ] {
        record(
            metrics,
            id,
            name,
            value,
            MetricUnit::Bytes,
            MetricMode::Memory,
            &[
                ("leaves", 1_000),
                ("batch", 16),
                ("warmup", 16),
                ("rounds", 500),
            ],
        );
    }
}

/**
 * Measure steady state, transaction, contention, and registration allocations.
 */
fn allocation_workloads(metrics: &mut Vec<MetricValue>, plan: &SamplingPlan) {
    let warmup = plan.warmup_operations as usize;
    let iterations = plan.iterations;
    let registry = Registry::new();
    let scalar = registry.register("/scalar", 42.0_f64).unwrap();
    let observer = registry.observer();
    observer.observe(&["/scalar".into()]).unwrap();
    black_box(registry.read("/scalar").unwrap());
    black_box(scalar.read(&registry).unwrap());
    black_box(observer.poll().unwrap());
    registry.transaction().commit().unwrap();

    let (calls, bytes) = measure_allocations(plan, iterations, || {
        black_box(registry.read("/scalar").unwrap());
    });
    record_allocations(
        metrics,
        "leaf_read_f64",
        "f64 leaf read",
        calls,
        bytes,
        &[
            ("leaves", 1),
            ("warmup", warmup),
            ("iterations", iterations as usize),
        ],
    );
    let (calls, bytes) = measure_allocations(plan, iterations, || {
        black_box(scalar.read(&registry).unwrap());
    });
    record_allocations(
        metrics,
        "typed_read_f64",
        "Typed f64 read",
        calls,
        bytes,
        &[
            ("leaves", 1),
            ("warmup", warmup),
            ("iterations", iterations as usize),
        ],
    );
    let (calls, bytes) = measure_allocations(plan, iterations, || {
        black_box(observer.poll().unwrap());
    });
    record_allocations(
        metrics,
        "unchanged_poll",
        "Unchanged poll",
        calls,
        bytes,
        &[
            ("leaves", 1),
            ("observers", 1),
            ("warmup", warmup),
            ("iterations", iterations as usize),
        ],
    );
    let (calls, bytes) = measure_allocations(plan, iterations, || {
        registry.transaction().commit().unwrap();
    });
    record_allocations(
        metrics,
        "empty_commit",
        "Empty commit",
        calls,
        bytes,
        &[
            ("leaves", 1),
            ("warmup", warmup),
            ("iterations", iterations as usize),
        ],
    );

    let paths: Vec<String> = (0..16).map(|index| format!("/scalar{index}")).collect();
    let _handles: Vec<Handle<f64>> = paths
        .iter()
        .enumerate()
        .map(|(index, path)| registry.register(path, index as f64).unwrap())
        .collect();
    let half = plan.scaled(1, 2).iterations;
    let (calls, bytes) = measure_allocations(plan, half, || {
        black_box(registry.read_many(&paths).unwrap());
    });
    record_allocations(
        metrics,
        "read_many_16",
        "Read 16 leaves",
        calls,
        bytes,
        &[
            ("leaves", 17),
            ("batch", 16),
            ("warmup", warmup),
            ("iterations", half as usize),
        ],
    );

    let mut next = 1.0_f64;
    let (calls, bytes) = measure_allocations(plan, half, || {
        let mut transaction = registry.transaction();
        transaction.set(&scalar, next).unwrap();
        transaction.commit().unwrap();
        next += 1.0;
    });
    record_allocations(
        metrics,
        "changed_f64_transaction",
        "Changed f64 transaction",
        calls,
        bytes,
        &[
            ("leaves", 17),
            ("batch", 1),
            ("warmup", warmup),
            ("iterations", half as usize),
        ],
    );
    let same = scalar.read(&registry).unwrap();
    let (calls, bytes) = measure_allocations(plan, half, || {
        let mut transaction = registry.transaction();
        transaction.set(&scalar, same).unwrap();
        transaction.commit().unwrap();
    });
    record_allocations(
        metrics,
        "unchanged_f64_transaction",
        "Unchanged f64 transaction",
        calls,
        bytes,
        &[
            ("leaves", 17),
            ("batch", 1),
            ("warmup", warmup),
            ("iterations", half as usize),
        ],
    );

    let contended_registry = Registry::new();
    let contended_handles: Vec<Handle<f64>> = (0..16)
        .map(|index| {
            contended_registry
                .register(&format!("/contended/leaf{index}"), 0.0_f64)
                .unwrap()
        })
        .collect();
    let mut calls = 0_u64;
    let mut bytes = 0_u64;
    let contended_iterations = plan.scaled(1, 5).iterations;
    for sequence in 1..=contended_iterations {
        let value = sequence as f64;
        let mut staged = contended_registry.transaction();
        let mut preempt = contended_registry.transaction();
        for handle in &contended_handles {
            staged.set(handle, value + 0.5).unwrap();
            preempt.set(handle, value).unwrap();
        }
        preempt.commit().unwrap();
        let ((), snapshot) = measure_operation_snapshot(|| staged.commit().unwrap());
        calls += snapshot.counters.allocation_count;
        bytes += snapshot.counters.allocated_bytes + snapshot.counters.reallocated_bytes;
    }
    record_allocations(
        metrics,
        "contended_refresh_16",
        "Contended refresh of 16 f64 leaves",
        calls as f64 / contended_iterations as f64,
        bytes as f64 / contended_iterations as f64,
        &[
            ("leaves", 16),
            ("batch", 16),
            ("warmup", 0),
            ("iterations", contended_iterations as usize),
        ],
    );

    let registration_registry = Registry::new();
    let registration_iterations = iterations;
    let mut calls = 0_u64;
    let mut bytes = 0_u64;
    for index in 0..registration_iterations {
        let path = format!("/register/leaf{index}");
        let (handle, snapshot) = measure_operation_snapshot(|| {
            registration_registry.register(&path, index as f64).unwrap()
        });
        black_box(handle);
        calls += snapshot.counters.allocation_count;
        bytes += snapshot.counters.allocated_bytes + snapshot.counters.reallocated_bytes;
    }
    record_allocations(
        metrics,
        "register_f64_leaf",
        "Register f64 leaf",
        calls as f64 / registration_iterations as f64,
        bytes as f64 / registration_iterations as f64,
        &[
            ("leaves", registration_iterations as usize),
            ("warmup", 0),
            ("iterations", registration_iterations as usize),
        ],
    );
}

/** Run the crate-owned memory benchmark. */
/// Run the memory benchmark through the shared external benchmark protocol.
fn main() {
    boundless_benchmark::external::run_main(MemoryBenchmark);
}
