//! Allocation accounting is isolated to this test binary and counts activity on the test thread.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::hint::black_box;

use boundless_state::Registry;

thread_local! {
    static ALLOCATION_CALLS: Cell<usize> = const { Cell::new(0) };
    static DEALLOCATION_CALLS: Cell<usize> = const { Cell::new(0) };
    static ALLOCATED_BYTES: Cell<usize> = const { Cell::new(0) };
}

/**
 * Global allocator wrapper that forwards storage to System and counts current-thread activity.
 */
struct ThreadCountingAllocator;

/**
 * Record successful heap allocation activity on the calling test thread.
 */
fn record_allocation(size: usize) {
    let _ = ALLOCATION_CALLS.try_with(|calls| calls.set(calls.get() + 1));
    let _ = ALLOCATED_BYTES.try_with(|bytes| bytes.set(bytes.get() + size));
}

/**
 * Record heap deallocation activity on the calling test thread.
 */
fn record_deallocation() {
    let _ = DEALLOCATION_CALLS.try_with(|calls| calls.set(calls.get() + 1));
}

/**
 * Instrumented allocation implementation used only by the bounded allocation checks.
 */
unsafe impl GlobalAlloc for ThreadCountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() {
            record_allocation(layout.size());
        }
        pointer
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc_zeroed(layout) };
        if !pointer.is_null() {
            record_allocation(layout.size());
        }
        pointer
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) };
        record_deallocation();
    }

    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let new_pointer = unsafe { System.realloc(pointer, layout, new_size) };
        if !new_pointer.is_null() {
            record_allocation(new_size);
            record_deallocation();
        }
        new_pointer
    }
}

#[global_allocator]
static ALLOCATOR: ThreadCountingAllocator = ThreadCountingAllocator;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct AllocationActivity {
    allocations: usize,
    deallocations: usize,
    allocated_bytes: usize,
}

/**
 * Snapshot allocation activity accumulated on the current thread.
 */
fn activity() -> AllocationActivity {
    AllocationActivity {
        allocations: ALLOCATION_CALLS.with(Cell::get),
        deallocations: DEALLOCATION_CALLS.with(Cell::get),
        allocated_bytes: ALLOCATED_BYTES.with(Cell::get),
    }
}

/**
 * Measure heap activity caused by one synchronous operation on the current thread.
 */
fn measure<T>(operation: impl FnOnce() -> T) -> (T, AllocationActivity) {
    let before = activity();
    let result = operation();
    let after = activity();
    (
        result,
        AllocationActivity {
            allocations: after.allocations - before.allocations,
            deallocations: after.deallocations - before.deallocations,
            allocated_bytes: after.allocated_bytes - before.allocated_bytes,
        },
    )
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
    assert_eq!(
        json_read,
        AllocationActivity::default(),
        "scalar JSON reads"
    );

    let (_, typed_read) = measure(|| {
        for _ in 0..1_000 {
            black_box(handle.read(&registry).unwrap());
        }
    });
    assert_eq!(
        typed_read,
        AllocationActivity::default(),
        "typed scalar reads"
    );

    let (_, unchanged_poll) = measure(|| {
        for _ in 0..1_000 {
            black_box(observer.poll().unwrap());
        }
    });
    assert_eq!(
        unchanged_poll,
        AllocationActivity::default(),
        "unchanged observer polls"
    );

    let (_, empty_commit) = measure(|| {
        for _ in 0..1_000 {
            registry.transaction().commit().unwrap();
        }
    });
    assert_eq!(
        empty_commit,
        AllocationActivity::default(),
        "empty transaction commits"
    );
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
    assert!(read_many.allocations <= 4, "{read_many:?}");
    assert!(read_many.allocated_bytes <= 1_024, "{read_many:?}");

    let mut next = 1.0_f64;
    let (_, changed_commits) = measure(|| {
        for _ in 0..100 {
            let mut transaction = registry.transaction();
            transaction.set(&scalar, next).unwrap();
            transaction.commit().unwrap();
            next += 1.0;
        }
    });
    assert!(changed_commits.allocations <= 500, "{changed_commits:?}");
    assert!(
        changed_commits.allocated_bytes <= 102_400,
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
        unchanged_commits.allocations <= changed_commits.allocations,
        "unchanged={unchanged_commits:?}, changed={changed_commits:?}"
    );
    assert!(
        unchanged_commits.allocated_bytes <= 102_400,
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
        assert_eq!(refresh.allocations, 0, "{refresh:?}");
        assert_eq!(refresh.allocated_bytes, 0, "{refresh:?}");
    }
}
