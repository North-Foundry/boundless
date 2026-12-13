//! Measure live requested bytes in the original one-tick fixture pool.

use boundless_benchmark::{
    BenchmarkParameters, BenchmarkWorkload, WorkloadSettings,
    measurement::allocations::measure_operation, worker::standard_registry,
};

/**
 * Count net heap growth from construction to preactivation, then verify
 * that dropping the pool releases exactly that much requested storage.
 */
fn retained(workload: &dyn BenchmarkWorkload, parameters: &BenchmarkParameters, count: u64) -> i64 {
    let settings = WorkloadSettings {
        logical_tick_ns: 1_000_000,
        execution_budget_ns: 250_000,
        warmup_operations: 0,
        iterations: count,
        repetitions: 1,
        batch_size: 1,
        seed: 1,
        max_workload_duration_ns: 3_600_000_000_000,
    };
    let (pool, creation) = measure_operation(|| workload.prepare(parameters, &settings).unwrap());
    let (_, destruction) = measure_operation(|| drop(pool));
    let bytes = creation.net_requested_bytes();
    assert!(bytes > 0);
    assert_eq!(bytes, -destruction.net_requested_bytes());
    bytes
}

/**
 * Difference two pool sizes to exclude fixed probe and workload metadata.
 */
fn main() {
    let registry = standard_registry().unwrap();
    let workload = registry.get("execution.prepared_cycle", 1).unwrap();
    println!("axes,interface,case,bytes_per_entry,fixed_bytes");
    for axes in [1_usize, 3, 6, 12, 32, 64] {
        for interface in ["owned", "prepared"] {
            for case in ["steady", "validated"] {
                let parameters = BenchmarkParameters::new()
                    .with("case", case)
                    .with("interface", interface)
                    .with("axis_count", axes);
                let one = retained(workload, &parameters, 1);
                let entry = retained(workload, &parameters, 2) - one;
                let fixed = one - entry;
                assert_eq!(retained(workload, &parameters, 16), fixed + 16 * entry);
                println!("{axes},{interface},{case},{entry},{fixed}");
            }
        }
    }
}
