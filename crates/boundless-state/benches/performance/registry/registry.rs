//! Boundless state registry latency and throughput benchmark.
//!
//! Measures public type layout, registration, reads, transactions, observer
//! snapshots and polls, and reader/writer contention through the Boundless
//! state API using the shared external benchmark protocol.

use std::hint::black_box;
use std::mem::{align_of, size_of};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Barrier, Mutex};
use std::thread;

use boundless_benchmark::external::{
    ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
    MEASUREMENT_METHODOLOGY_VERSION,
};
use boundless_benchmark::measurement::sampling::{measure_once_ns, sample_prepared_individual_ns};
use boundless_benchmark::measurement::{
    AdaptiveSamples, AdaptiveSamplingRecord, SamplingPlan, sample_adaptive_average_ns,
    sample_adaptive_prepared_ns,
};
use boundless_benchmark::metric::{
    MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
    MetricSummary, MetricTolerance, MetricUnit, MetricValue,
};
use boundless_state::{Batch, Handle, Registry, Transaction};
use serde::Serialize;

/// Stable identifier used by requests and metric comparability metadata.
const BENCHMARK_ID: &str = "boundless-state:registry";

/// Crate-owned state registry benchmark.
struct RegistryBenchmark;

impl ExternalBenchmark for RegistryBenchmark {
    /** Return the identity of the state registry benchmark. */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: BENCHMARK_ID.into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Throughput],
        }
    }

    /** Run only the requested measurement families. */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let mut metrics = Vec::new();
        let plan = SamplingPlan::from_settings(&request.settings);
        if request.modes.contains(&MetricMode::Latency) {
            layout_workloads(&mut metrics);
            registry_scenario_workloads(&mut metrics);
            transaction_workloads(&mut metrics, &plan);
            typed_read_workloads(&mut metrics, &plan);
            read_and_observer_workloads(&mut metrics, &plan);
        }
        if request.modes.contains(&MetricMode::Throughput) {
            contention_workloads(&mut metrics, &plan);
        }
        ExternalResult::passed(&self.identity(), metrics).expect("valid registry metrics")
    }
}

/**
 * Record samples with their measurement boundary and fixture parameters.
 */
#[allow(clippy::too_many_arguments)]
fn record(
    metrics: &mut Vec<MetricValue>,
    id: &str,
    name: &str,
    unit: MetricUnit,
    direction: MetricDirection,
    mode: MetricMode,
    aggregation: MetricAggregation,
    parameters: &[(&str, usize)],
    samples: &[f64],
    plan: Option<&SamplingPlan>,
    sampling: Option<&AdaptiveSamplingRecord>,
) {
    let mut comparability = MetricComparability::new(
        BENCHMARK_ID,
        1,
        1,
        MEASUREMENT_METHODOLOGY_VERSION,
        mode,
        aggregation,
    );
    if direction == MetricDirection::Neutral {
        comparability = comparability.deterministic();
    }
    for (key, value) in parameters {
        if plan.is_some() && matches!(*key, "warmup" | "iterations" | "repetitions") {
            continue;
        }
        comparability = comparability.with_parameter(*key, value.to_string());
    }
    if let Some(plan) = plan {
        comparability = comparability
            .with_parameter("warmup", plan.warmup_operations.to_string())
            .with_parameter("iterations", plan.iterations.to_string());
    }
    if let Some(sampling) = sampling {
        if let Some(plan) = plan {
            comparability =
                comparability.with_parameter("repetitions", plan.min_samples.to_string());
        }
        comparability = comparability
            .with_parameter("min_samples", sampling.min_samples.to_string())
            .with_parameter("max_samples", sampling.max_samples.to_string())
            .with_parameter("sampling_budget_ns", sampling.budget_ns.to_string())
            .with_parameter(
                "relative_sample_error_target",
                sampling.target_relative_standard_error.to_string(),
            );
    }
    let tolerance = if direction == MetricDirection::Neutral {
        MetricTolerance::exact()
    } else {
        MetricTolerance::default_timing()
    };
    let definition = MetricDefinition::new(id, name, unit, direction, tolerance, comparability)
        .expect("valid metric definition");
    let summary = MetricSummary::from_samples(samples, aggregation).expect("finite samples");
    let mut value = MetricValue::new(definition, summary)
        .expect("valid metric value")
        .with_observations(samples.to_vec());
    if let Some(sampling) = sampling {
        value = value.with_sampling(sampling.clone());
    }
    metrics.push(value);
}

/**
 * Record a single total time for a whole-registry scenario.
 */
fn record_total(
    metrics: &mut Vec<MetricValue>,
    id: &str,
    name: &str,
    parameters: &[(&str, usize)],
    elapsed: u64,
) {
    record(
        metrics,
        id,
        name,
        MetricUnit::Nanoseconds,
        MetricDirection::LowerIsBetter,
        MetricMode::Latency,
        MetricAggregation::Single,
        parameters,
        &[elapsed as f64],
        None,
        None,
    );
}

/**
 * Record the median of per-run average timings, optionally normalized per leaf.
 */
fn record_average(
    metrics: &mut Vec<MetricValue>,
    id: &str,
    name: &str,
    plan: &SamplingPlan,
    parameters: &[(&str, usize)],
    samples: &AdaptiveSamples,
    batch: Option<usize>,
) {
    let values = &samples.samples;
    record(
        metrics,
        id,
        name,
        MetricUnit::Nanoseconds,
        MetricDirection::LowerIsBetter,
        MetricMode::Latency,
        MetricAggregation::Median,
        parameters,
        values,
        Some(plan),
        Some(&samples.record),
    );
    if let Some(batch) = batch {
        let per_leaf: Vec<_> = values.iter().map(|value| value / batch as f64).collect();
        record(
            metrics,
            &format!("{id}_per_leaf"),
            &format!("{name} per leaf"),
            MetricUnit::Nanoseconds,
            MetricDirection::LowerIsBetter,
            MetricMode::Latency,
            MetricAggregation::Median,
            parameters,
            &per_leaf,
            Some(plan),
            Some(&samples.record),
        );
    }
}

/**
 * Collect three averages after the original two runs of warm-up.
 */
fn average_samples(plan: &SamplingPlan, operation: impl FnMut()) -> AdaptiveSamples {
    sample_adaptive_average_ns(plan, operation).expect("valid timing plan")
}

/**
 * Time only the staged commit after a preempting commit, excluding preparation.
 */
fn contended_samples(
    plan: &SamplingPlan,
    mut prepare: impl FnMut() -> (Transaction, Transaction),
) -> AdaptiveSamples {
    sample_adaptive_prepared_ns(
        plan,
        || {
            let (staged, preempt) = prepare();
            preempt.commit().unwrap();
            Some(staged)
        },
        |staged| {
            staged.take().unwrap().commit().unwrap();
        },
    )
    .expect("valid prepared timing plan")
}

/// Serializable structured value used by typed and JSON read workloads.
#[derive(Clone, Serialize)]
struct Payload {
    position: f64,
    velocity: f64,
    flags: u64,
    label: String,
}

/**
 * Record public type sizes and alignments in bytes.
 */
fn layout_workloads(metrics: &mut Vec<MetricValue>) {
    for (id, name, size, alignment) in [
        (
            "registry",
            "Registry",
            size_of::<Registry>(),
            align_of::<Registry>(),
        ),
        (
            "handle_f64",
            "Handle<f64>",
            size_of::<Handle<f64>>(),
            align_of::<Handle<f64>>(),
        ),
        (
            "handle_string",
            "Handle<String>",
            size_of::<Handle<String>>(),
            align_of::<Handle<String>>(),
        ),
        ("batch", "Batch", size_of::<Batch>(), align_of::<Batch>()),
    ] {
        for (suffix, value) in [("size", size), ("alignment", alignment)] {
            record(
                metrics,
                &format!("{id}_{suffix}"),
                &format!("{name} {suffix}"),
                MetricUnit::Bytes,
                MetricDirection::Neutral,
                MetricMode::Latency,
                MetricAggregation::Single,
                &[],
                &[value as f64],
                None,
                None,
            );
        }
    }
}

/**
 * Measure registration, snapshots, per-leaf updates, and coalesced observer batches.
 */
fn registry_scenario_workloads(metrics: &mut Vec<MetricValue>) {
    for node_count in [100, 1_000, 10_000] {
        let mut fixture = None;
        let registration = measure_once_ns(|| {
            let registry = Registry::new();
            let mut handles = Vec::with_capacity(node_count);
            for index in 0..node_count {
                handles.push(
                    registry
                        .register(&format!("/machine/axes/X{index}/actual"), index as f64)
                        .unwrap(),
                );
            }
            fixture = Some((registry, handles));
        });
        let (registry, handles) = fixture.unwrap();
        let observers: Vec<_> = (0..16).map(|_| registry.observer()).collect();
        let snapshots = measure_once_ns(|| {
            for observer in &observers {
                let snapshot = observer.observe(&["/machine".into()]).unwrap();
                black_box(serde_json::to_vec(&snapshot).unwrap());
            }
        });
        let updates = measure_once_ns(|| {
            for (index, handle) in handles.iter().enumerate() {
                let mut transaction = registry.transaction();
                transaction.set(handle, index as f64 + 0.25).unwrap();
                transaction.commit().unwrap();
            }
        });
        let observer = registry.observer();
        let _ = observer.observe(&["/machine".into()]).unwrap();
        let change_batch = measure_once_ns(|| {
            for iteration in 0..100 {
                let mut transaction = registry.transaction();
                transaction
                    .set(&handles[0], 88.25 + iteration as f64)
                    .unwrap();
                transaction.commit().unwrap();
                black_box(observer.poll().unwrap());
            }
        });
        let multi = measure_once_ns(|| {
            for iteration in 0..100 {
                let mut transaction = registry.transaction();
                for handle in &handles[..16] {
                    transaction.set(handle, iteration as f64).unwrap();
                }
                transaction.commit().unwrap();
            }
        });
        let mut lengths = [0; 16];
        let slow = measure_once_ns(|| {
            for (index, observer) in observers.iter().enumerate() {
                let batch = observer.poll().unwrap();
                lengths[index] = batch.payload.len();
                black_box(serde_json::to_vec(&batch).unwrap());
            }
        });
        assert!(lengths.iter().all(|length| *length == node_count));
        let suffix = format!("nodes_{node_count}");
        let nodes = [("nodes", node_count)];
        record_total(
            metrics,
            &format!("registry_register_{suffix}"),
            "Whole-registry registration",
            &nodes,
            registration,
        );
        record_total(
            metrics,
            &format!("registry_update_each_{suffix}"),
            "Whole-registry update each leaf",
            &nodes,
            updates,
        );
        record_total(
            metrics,
            &format!("registry_snapshots_json_{suffix}"),
            "16 observer snapshots and JSON",
            &[("nodes", node_count), ("observers", 16)],
            snapshots,
        );
        record_total(
            metrics,
            &format!("registry_change_poll_{suffix}"),
            "100 changes and polls",
            &[("nodes", node_count), ("iterations", 100), ("batch", 1)],
            change_batch,
        );
        record_total(
            metrics,
            &format!("registry_transactions_{suffix}"),
            "100 transactions of 16 leaves",
            &[("nodes", node_count), ("iterations", 100), ("batch", 16)],
            multi,
        );
        record_total(
            metrics,
            &format!("registry_slow_observers_json_{suffix}"),
            "16 slow observer polls and JSON",
            &[("nodes", node_count), ("observers", 16)],
            slow,
        );
    }
}

/**
 * Measure scalar, structured, unchanged, and consistently preempted transactions.
 */
fn transaction_workloads(metrics: &mut Vec<MetricValue>, plan: &SamplingPlan) {
    let registry = Registry::new();
    let mut handles = Vec::with_capacity(10_000);
    for index in 0..10_000 {
        handles.push(
            registry
                .register(&format!("/bench/leaf{index}"), 0.0_f64)
                .unwrap(),
        );
    }
    for batch in [1_usize, 16, 64] {
        let batch_plan = match batch {
            1 => *plan,
            16 => plan.scaled(3, 10),
            _ => plan.scaled(1, 10),
        };
        let mut value = 1.0_f64;
        let samples = average_samples(&batch_plan, || {
            let mut tx = registry.transaction();
            let start = (value as usize) % (handles.len() - batch);
            for handle in &handles[start..start + batch] {
                tx.set(handle, value).unwrap();
            }
            tx.commit().unwrap();
            value += 1.0;
        });
        record_average(
            metrics,
            &format!("changed_f64_batch_{batch}"),
            "Changed f64 transaction",
            &batch_plan,
            &[("nodes", 10_000), ("batch", batch)],
            &samples,
            Some(batch),
        );
    }
    let stable_registry = Registry::new();
    let stable_handles: Vec<Handle<f64>> = (0..64)
        .map(|index| {
            stable_registry
                .register(&format!("/stable/leaf{index}"), 7.0_f64)
                .unwrap()
        })
        .collect();
    let unchanged_plan = plan.scaled(3, 10);
    let samples = average_samples(&unchanged_plan, || {
        let mut tx = stable_registry.transaction();
        for handle in &stable_handles[..16] {
            tx.set(handle, 7.0_f64).unwrap();
        }
        tx.commit().unwrap();
    });
    record_average(
        metrics,
        "unchanged_f64_batch_16",
        "Unchanged f64 transaction",
        &unchanged_plan,
        &[("nodes", 64), ("batch", 16)],
        &samples,
        Some(16),
    );

    let contended_registry = Registry::new();
    let contended_handles: Vec<Handle<f64>> = (0..16)
        .map(|index| {
            contended_registry
                .register(&format!("/contended/leaf{index}"), 0.0_f64)
                .unwrap()
        })
        .collect();
    let mut sequence = 1_u64;
    let contended_plan = plan.scaled(3, 10);
    let samples = contended_samples(&contended_plan, || {
        let value = sequence as f64;
        sequence += 1;
        let mut staged = contended_registry.transaction();
        let mut preempt = contended_registry.transaction();
        for handle in &contended_handles {
            staged.set(handle, value + 0.5).unwrap();
            preempt.set(handle, value).unwrap();
        }
        (staged, preempt)
    });
    record_average(
        metrics,
        "contended_refresh_f64_batch_16",
        "Contended f64 refresh commit",
        &contended_plan,
        &[("nodes", 16), ("batch", 16)],
        &samples,
        Some(16),
    );

    let payload_registry = Registry::new();
    let payload_handles: Vec<Handle<Payload>> = (0..1_000)
        .map(|index| {
            payload_registry
                .register(
                    &format!("/payload/leaf{index}"),
                    Payload {
                        position: 0.0,
                        velocity: 0.0,
                        flags: index as u64,
                        label: format!("payload-{index:04}-label"),
                    },
                )
                .unwrap()
        })
        .collect();
    let mut sequence = 1_u64;
    let payload_plan = plan.scaled(3, 20);
    let samples = average_samples(&payload_plan, || {
        let mut tx = payload_registry.transaction();
        for offset in 0..16 {
            let index = (sequence as usize + offset) % payload_handles.len();
            tx.set(
                &payload_handles[index],
                Payload {
                    position: sequence as f64 * 0.25,
                    velocity: sequence as f64 * 0.125,
                    flags: sequence,
                    label: format!("payload-{sequence:08}-updated"),
                },
            )
            .unwrap();
        }
        tx.commit().unwrap();
        sequence += 1;
    });
    record_average(
        metrics,
        "changed_struct_batch_16",
        "Changed struct transaction",
        &payload_plan,
        &[("nodes", 1_000), ("batch", 16)],
        &samples,
        Some(16),
    );

    let contended_payload_registry = Registry::new();
    let contended_payload_handles: Vec<Handle<Payload>> = (0..16)
        .map(|index| {
            contended_payload_registry
                .register(
                    &format!("/contended-payload/leaf{index}"),
                    Payload {
                        position: 0.0,
                        velocity: 0.0,
                        flags: 0,
                        label: format!("payload-{index:04}-label"),
                    },
                )
                .unwrap()
        })
        .collect();
    let mut sequence = 1_u64;
    let contended_payload_plan = plan.scaled(3, 20);
    let samples = contended_samples(&contended_payload_plan, || {
        let value = sequence;
        sequence += 1;
        let mut staged = contended_payload_registry.transaction();
        let mut preempt = contended_payload_registry.transaction();
        for (index, handle) in contended_payload_handles.iter().enumerate() {
            staged
                .set(
                    handle,
                    Payload {
                        position: value as f64 + 0.5,
                        velocity: value as f64,
                        flags: value,
                        label: format!("staged-{value:08}-{index:04}"),
                    },
                )
                .unwrap();
            preempt
                .set(
                    handle,
                    Payload {
                        position: value as f64,
                        velocity: value as f64,
                        flags: value,
                        label: format!("preempt-{value:08}-{index:04}"),
                    },
                )
                .unwrap();
        }
        (staged, preempt)
    });
    record_average(
        metrics,
        "contended_refresh_struct_batch_16",
        "Contended struct refresh commit",
        &contended_payload_plan,
        &[("nodes", 16), ("batch", 16)],
        &samples,
        Some(16),
    );
}

/**
 * Measure typed handle reads for scalar and structured values.
 */
fn typed_read_workloads(metrics: &mut Vec<MetricValue>, plan: &SamplingPlan) {
    let registry = Registry::new();
    let scalar = registry.register("/typed/scalar", 42.0_f64).unwrap();
    let scalar_plan = plan.scaled(100, 1);
    let samples = average_samples(&scalar_plan, || {
        black_box(scalar.read(&registry).unwrap());
    });
    record_average(
        metrics,
        "typed_read_f64",
        "Typed f64 read",
        &scalar_plan,
        &[("nodes", 1)],
        &samples,
        None,
    );

    let payload = registry
        .register(
            "/typed/payload",
            Payload {
                position: 1.5,
                velocity: -2.5,
                flags: 7,
                label: "typed-payload".into(),
            },
        )
        .unwrap();
    let payload_plan = plan.scaled(10, 1);
    let samples = average_samples(&payload_plan, || {
        black_box(payload.read(&registry).unwrap());
    });
    record_average(
        metrics,
        "typed_read_struct",
        "Typed struct read",
        &payload_plan,
        &[("nodes", 2)],
        &samples,
        None,
    );
    assert_eq!(scalar.read(&registry).unwrap(), 42.0);
    assert_eq!(payload.read(&registry).unwrap().label, "typed-payload");
}

/// Observer poll result whose correctness is checked after timing stops.
struct CheckedPoll(Option<Batch>);

impl Drop for CheckedPoll {
    /** Check the returned batch after the timer has stopped. */
    fn drop(&mut self) {
        assert_eq!(self.0.as_ref().expect("poll result").payload.len(), 16);
    }
}

/**
 * Measure hierarchical reads, multi-path snapshots, and observer polling.
 */
fn read_and_observer_workloads(metrics: &mut Vec<MetricValue>, plan: &SamplingPlan) {
    let registry = Registry::new();
    let mut group_handles = Vec::new();
    for group in 0..100 {
        for leaf in 0..100 {
            let handle = registry
                .register(
                    &format!("/tree/group{group}/leaf{leaf}"),
                    (group * 100 + leaf) as f64,
                )
                .unwrap();
            if group == 0 {
                group_handles.push(handle);
            }
        }
    }
    for (id, name, path, scaled_plan, leaves) in [
        (
            "subtree_read_100",
            "Read subtree of 100 leaves",
            "/tree/group0",
            plan.scaled(1, 32),
            100,
        ),
        (
            "subtree_read_10000",
            "Read subtree of 10000 leaves",
            "/tree",
            plan.scaled(1, 200),
            10_000,
        ),
        (
            "leaf_read",
            "Read leaf",
            "/tree/group50/leaf50",
            plan.scaled(5, 1),
            1,
        ),
    ] {
        let samples = average_samples(&scaled_plan, || {
            black_box(registry.read(path).unwrap());
        });
        record_average(
            metrics,
            id,
            name,
            &scaled_plan,
            &[("nodes", 10_000), ("leaves", leaves)],
            &samples,
            None,
        );
    }
    let paths: Vec<String> = (0..16)
        .map(|index| format!("/tree/group{}/leaf{}", index * 5, index * 3))
        .collect();
    let read_many_plan = plan.scaled(1, 2);
    let samples = average_samples(&read_many_plan, || {
        black_box(registry.read_many(&paths).unwrap());
    });
    record_average(
        metrics,
        "read_many_16",
        "Read 16 leaves",
        &read_many_plan,
        &[("nodes", 10_000), ("batch", 16)],
        &samples,
        None,
    );

    let observer = registry.observer();
    let roots = vec!["/tree/group0".to_string()];
    let observe_plan = plan.scaled(1, 32);
    let samples = average_samples(&observe_plan, || {
        black_box(observer.observe(&roots).unwrap());
    });
    record_average(
        metrics,
        "observe_snapshot_100",
        "Observe snapshot of 100 leaves",
        &observe_plan,
        &[("nodes", 10_000), ("leaves", 100)],
        &samples,
        None,
    );
    let batch = observer.poll().unwrap();
    assert!(batch.payload.is_empty() && batch.removed.is_empty());
    let poll_plan = plan.scaled(5, 1);
    let samples = average_samples(&poll_plan, || {
        black_box(observer.poll().unwrap());
    });
    record_average(
        metrics,
        "poll_unchanged",
        "Unchanged poll",
        &poll_plan,
        &[("nodes", 10_000), ("leaves", 100)],
        &samples,
        None,
    );
    let batch = observer.poll().unwrap();
    assert!(batch.payload.is_empty() && batch.removed.is_empty());

    let mut iteration = 101_u64;
    let poll_changed_plan = plan.scaled(1, 5);
    let samples = sample_prepared_individual_ns(
        poll_changed_plan.warmup_operations,
        poll_changed_plan.iterations,
        || {
            let mut tx = registry.transaction();
            for handle in &group_handles[..16] {
                tx.set(handle, iteration as f64).unwrap();
            }
            tx.commit().unwrap();
            iteration += 1;
            Ok::<_, ()>(CheckedPoll(None))
        },
        |result| {
            result.0 = Some(observer.poll().unwrap());
            Ok(())
        },
    )
    .expect("valid individual timing plan");
    record(
        metrics,
        "poll_changed_16",
        "Poll 16 changed leaves",
        MetricUnit::Nanoseconds,
        MetricDirection::LowerIsBetter,
        MetricMode::Latency,
        MetricAggregation::Mean,
        &[("nodes", 10_000), ("leaves", 100), ("batch", 16)],
        &samples,
        Some(&poll_changed_plan),
        None,
    );
}

/**
 * Measure writer throughput alongside independent readers.
 */
struct ContentionFixture {
    registry: Registry,
    handles: Vec<Handle<f64>>,
    stop: Arc<AtomicBool>,
    measuring: Arc<AtomicBool>,
    read_count: Arc<AtomicUsize>,
    read_counts: Arc<Mutex<Vec<u64>>>,
    readers: Vec<thread::JoinHandle<()>>,
}

impl Drop for ContentionFixture {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        for reader in self.readers.drain(..) {
            reader.join().unwrap();
        }
        self.read_counts
            .lock()
            .unwrap()
            .push(self.read_count.load(Ordering::Relaxed) as u64);
    }
}

fn contention_workloads(metrics: &mut Vec<MetricValue>, plan: &SamplingPlan) {
    for readers in [0_usize, 1, 4] {
        let contention_plan = plan.scaled(5, 1);
        let transactions = contention_plan.iterations as usize;
        let sample_plan = SamplingPlan {
            warmup_operations: 0,
            iterations: 1,
            min_samples: contention_plan.min_samples,
            max_samples: contention_plan.max_samples,
            budget: contention_plan.budget,
            relative_sample_error: contention_plan.relative_sample_error,
        };
        let read_counts = Arc::new(Mutex::new(Vec::new()));
        let samples = sample_adaptive_prepared_ns(
            &sample_plan,
            || {
                let registry = Registry::new();
                let handles: Vec<Handle<f64>> = (0..256)
                    .map(|index| {
                        registry
                            .register(&format!("/contention/leaf{index}"), 0.0_f64)
                            .unwrap()
                    })
                    .collect();
                let stop = Arc::new(AtomicBool::new(false));
                let measuring = Arc::new(AtomicBool::new(false));
                let barrier = Arc::new(Barrier::new(readers + 1));
                let read_count = Arc::new(AtomicUsize::new(0));
                let mut reader_threads = Vec::new();
                for _ in 0..readers {
                    let registry = registry.clone();
                    let stop = Arc::clone(&stop);
                    let barrier = Arc::clone(&barrier);
                    let read_count = Arc::clone(&read_count);
                    let measuring = Arc::clone(&measuring);
                    reader_threads.push(thread::spawn(move || {
                        barrier.wait();
                        let mut local = 0_usize;
                        while !stop.load(Ordering::Relaxed) {
                            black_box(registry.read("/contention/leaf0").unwrap());
                            if measuring.load(Ordering::Relaxed) {
                                local += 1;
                            }
                        }
                        read_count.fetch_add(local, Ordering::Relaxed);
                    }));
                }
                barrier.wait();
                ContentionFixture {
                    registry,
                    handles,
                    stop,
                    measuring,
                    read_count,
                    read_counts: Arc::clone(&read_counts),
                    readers: reader_threads,
                }
            },
            |fixture| {
                fixture.measuring.store(true, Ordering::Relaxed);
                for iteration in 0..transactions {
                    let mut tx = fixture.registry.transaction();
                    let base = (iteration * 16) % 256;
                    for offset in 0..16 {
                        tx.set(&fixture.handles[(base + offset) % 256], iteration as f64)
                            .unwrap();
                    }
                    tx.commit().unwrap();
                }
                fixture.measuring.store(false, Ordering::Relaxed);
            },
        )
        .expect("valid contention sampling plan");
        let elapsed_seconds: Vec<f64> = samples
            .samples
            .iter()
            .map(|nanoseconds| (nanoseconds / 1e9).max(1e-9))
            .collect();
        let writer_samples: Vec<f64> = elapsed_seconds
            .iter()
            .map(|seconds| transactions as f64 / seconds)
            .collect();
        let counts = read_counts.lock().unwrap().clone();
        assert_eq!(counts.len(), samples.samples.len());
        let reader_samples: Vec<f64> = counts
            .iter()
            .zip(&elapsed_seconds)
            .map(|(count, seconds)| *count as f64 / seconds)
            .collect();
        let parameters = [("nodes", 256), ("readers", readers), ("batch", 16)];
        record(
            metrics,
            &format!("contention_writer_readers_{readers}"),
            "Writer transactions per second",
            MetricUnit::OperationsPerSecond,
            MetricDirection::HigherIsBetter,
            MetricMode::Throughput,
            MetricAggregation::Median,
            &parameters,
            &writer_samples,
            Some(&contention_plan),
            Some(&samples.record),
        );
        record(
            metrics,
            &format!("contention_reader_readers_{readers}"),
            "Reader reads per second",
            MetricUnit::OperationsPerSecond,
            MetricDirection::HigherIsBetter,
            MetricMode::Throughput,
            MetricAggregation::Median,
            &parameters,
            &reader_samples,
            Some(&contention_plan),
            Some(&samples.record),
        );
    }
}

/** Run the crate-owned registry benchmark. */
/// Run the registry benchmark through the shared external benchmark protocol.
fn main() {
    boundless_benchmark::external::run_main(RegistryBenchmark);
}
