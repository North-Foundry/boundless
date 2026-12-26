//! Allocation accounting uses the centralized counting allocator on the test thread.

use std::hint::black_box;

use boundless_benchmark::measurement::allocations::{
    AllocationSnapshot, CountingAllocator, measure_operation_snapshot,
};
use boundless_state::Registry;

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/**
 * Measure heap activity caused by one synchronous operation on the current thread.
 */
fn measure<T>(operation: impl FnOnce() -> T) -> (T, AllocationSnapshot) {
    measure_operation_snapshot(operation)
}

fn assert_no_heap_activity(observed: AllocationSnapshot, context: &str) {
    assert_eq!(
        observed.counters.allocation_count, 0,
        "{context}: {observed:?}"
    );
    assert_eq!(
        observed.counters.deallocation_count, 0,
        "{context}: {observed:?}"
    );
    assert_eq!(
        observed.counters.allocated_bytes, 0,
        "{context}: {observed:?}"
    );
}

#[test]
/**
 * Verify scalar reads and unchanged polls and empty commits perform no heap activity.
 */
fn steady_state_scalar_reads_and_empty_operations_do_not_allocate() {
    let registry = Registry::new();
    let handle = registry.register("/scalar", 42.0_f64).unwrap();
    let observer = registry.observer();
    observer.observe(&["/scalar".into()]).unwrap();

    black_box(registry.read("/scalar").unwrap());
    black_box(handle.read(&registry).unwrap());
    black_box(observer.poll().unwrap());
    registry.transaction().commit().unwrap();

    let (_, json_read) = measure(|| {
        for _ in 0..1_000 {
            black_box(registry.read("/scalar").unwrap());
        }
    });
    assert_no_heap_activity(json_read, "scalar JSON reads");

    let (_, typed_read) = measure(|| {
        for _ in 0..1_000 {
            black_box(handle.read(&registry).unwrap());
        }
    });
    assert_no_heap_activity(typed_read, "typed scalar reads");

    let (_, unchanged_poll) = measure(|| {
        for _ in 0..1_000 {
            black_box(observer.poll().unwrap());
        }
    });
    assert_no_heap_activity(unchanged_poll, "unchanged observer polls");

    let (_, empty_commit) = measure(|| {
        for _ in 0..1_000 {
            registry.transaction().commit().unwrap();
        }
    });
    assert_no_heap_activity(empty_commit, "empty transaction commits");
}

#[test]
/**
 * Verify commit and multi-read allocation costs stay within explicit bounds per operation.
 */
fn transaction_and_multi_read_allocation_overhead_is_bounded() {
    let registry = Registry::new();
    let scalar = registry.register("/scalar", 0.0_f64).unwrap();
    let paths = vec!["/scalar".to_owned()];
    black_box(registry.read_many(&paths).unwrap());

    let (_, read_many) = measure(|| black_box(registry.read_many(&paths).unwrap()));
    assert!(read_many.counters.allocation_count <= 4, "{read_many:?}");
    assert!(read_many.counters.allocated_bytes <= 1_024, "{read_many:?}");

    let mut next = 1.0_f64;
    let (_, changed_commits) = measure(|| {
        for _ in 0..100 {
            let mut transaction = registry.transaction();
            transaction.set(&scalar, next).unwrap();
            transaction.commit().unwrap();
            next += 1.0;
        }
    });
    assert!(
        changed_commits.counters.allocation_count <= 500,
        "{changed_commits:?}"
    );
    assert!(
        changed_commits.counters.allocated_bytes <= 102_400,
        "{changed_commits:?}"
    );

    let same = scalar.read(&registry).unwrap();
    let (_, unchanged_commits) = measure(|| {
        for _ in 0..100 {
            let mut transaction = registry.transaction();
            transaction.set(&scalar, same).unwrap();
            transaction.commit().unwrap();
        }
    });
    assert!(
        unchanged_commits.counters.allocation_count <= changed_commits.counters.allocation_count,
        "unchanged={unchanged_commits:?}, changed={changed_commits:?}"
    );
    assert!(
        unchanged_commits.counters.allocated_bytes <= 102_400,
        "{unchanged_commits:?}"
    );
}

#[test]
/**
 * Verify a contention refresh and commit performs no heap allocations or allocation bytes.
 */
fn contended_refresh_commit_does_not_allocate() {
    let registry = Registry::new();
    let handles: Vec<_> = (0..16)
        .map(|index| {
            registry
                .register(&format!("/contended/leaf{index}"), 0.0_f64)
                .unwrap()
        })
        .collect();
    for sequence in 1..=64_u64 {
        let value = sequence as f64;
        let mut staged = registry.transaction();
        let mut preempt = registry.transaction();
        for handle in &handles {
            staged.set(handle, value + 0.5).unwrap();
            preempt.set(handle, value).unwrap();
        }
        preempt.commit().unwrap();
        let (_, refresh) = measure(|| staged.commit().unwrap());
        assert_eq!(refresh.counters.allocation_count, 0, "{refresh:?}");
        assert_eq!(refresh.counters.allocated_bytes, 0, "{refresh:?}");
    }
}

#[test]
/**
 * Verify an equal-value mapped commit adds no allocation to the locked commit,
 * and the cyclic reader acquires and confirms without heap activity.
 */
fn output_handoff_acquisition_and_confirmation_do_not_allocate() {
    use boundless_state::{Access, Component, StateDefinition, StateLifetime, StateSchema};

    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/output", true)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    component.require_read_write::<bool>("/output");
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let writer = bindings.write::<bool>("/output").unwrap();
    let (mut reader, receipt) = bindings.output_handoff(&["/output", "/output"]).unwrap();
    for _ in 0..1_000 {
        let mut batch = bindings.transaction();
        batch.set(&writer, true).unwrap();
        let (version, commit) = measure(|| batch.commit_versioned().unwrap());
        assert_eq!(commit.counters.allocation_count, 0, "{commit:?}");
        assert_eq!(commit.counters.allocated_bytes, 0, "{commit:?}");
        let (_, exchange) = measure(|| {
            let cutoff = reader.cutoff();
            assert_eq!(reader.pending(0, cutoff), Some((1, version)));
            assert_eq!(reader.pending(1, cutoff), Some((1, version)));
            reader.confirm(cutoff);
            assert_eq!(reader.pending(0, cutoff), None);
            black_box(receipt.transmitted(0, version));
        });
        assert_no_heap_activity(exchange, "mapped reader exchange");
    }
    let (_, closure) = measure(|| reader.close());
    assert_no_heap_activity(closure, "reader close");
    let (_, shutdown) = measure(|| drop(reader));
    assert_no_heap_activity(shutdown, "reader teardown with live receipt");
    assert!(receipt.closed());
}
