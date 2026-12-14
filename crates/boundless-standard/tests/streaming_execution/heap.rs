//! Thread-local System allocator accounting, adapted from the benchmark allocator.
//! The benchmark crate depends on standard, so this test uses its counting
//! approach without adding a dependency back to the benchmark crate.

use std::{
    alloc::{GlobalAlloc, Layout, System},
    cell::Cell,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Counts {
    allocations: usize,
    reallocations: usize,
    deallocations: usize,
    allocated_bytes: usize,
    reallocated_bytes: usize,
    deallocated_bytes: usize,
}

thread_local! {
    static FAIL_NEXT: Cell<bool> = const { Cell::new(false) };
    static MEASUREMENT: Cell<Option<Counts>> = const { Cell::new(None) };
}

struct CountingAllocator;

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/**
 * Record requests on the measured thread without allocating in a callback.
 */
fn record(update: impl FnOnce(&mut Counts)) {
    let _ = MEASUREMENT.try_with(|measurement| {
        if let Some(mut counts) = measurement.get() {
            update(&mut counts);
            measurement.set(Some(counts));
        }
    });
}

// SAFETY: Apart from an injected null result, requests are forwarded unchanged to System. The counters neither
// allocate nor dereference the request's pointer.
unsafe impl GlobalAlloc for CountingAllocator {
    /**
     * Count a successful allocation.
     */
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if FAIL_NEXT
            .try_with(|flag| flag.replace(false))
            .unwrap_or(false)
        {
            return std::ptr::null_mut();
        }
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() {
            record(|counts| {
                counts.allocations += 1;
                counts.allocated_bytes += layout.size();
            });
        }
        pointer
    }

    /**
     * Count a successful zero-initialized allocation.
     */
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc_zeroed(layout) };
        if !pointer.is_null() {
            record(|counts| {
                counts.allocations += 1;
                counts.allocated_bytes += layout.size();
            });
        }
        pointer
    }

    /**
     * Count a release using the original layout.
     */
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        record(|counts| {
            counts.deallocations += 1;
            counts.deallocated_bytes += layout.size();
        });
        unsafe { System.dealloc(pointer, layout) };
    }

    /**
     * Count a successful replacement of the original layout.
     */
    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        let resized = unsafe { System.realloc(pointer, layout, size) };
        if !resized.is_null() {
            record(|counts| {
                counts.allocations += 1;
                counts.reallocations += 1;
                counts.deallocations += 1;
                counts.reallocated_bytes += size;
                counts.deallocated_bytes += layout.size();
            });
        }
        resized
    }
}

struct Measurement;

impl Drop for Measurement {
    /**
     * Disable accounting even when an interpolation call panics.
     */
    fn drop(&mut self) {
        MEASUREMENT.with(|measurement| measurement.set(None));
    }
}

/**
 * Check allocation, reallocation, and deallocation counts and bytes.
 */
#[track_caller]
pub(super) fn assert_heap_free<T>(operation: impl FnOnce() -> T) -> T {
    MEASUREMENT.with(|measurement| {
        assert!(measurement.get().is_none());
        measurement.set(Some(Counts::default()));
    });
    let guard = Measurement;
    let result = operation();
    let counts = MEASUREMENT.with(|measurement| measurement.get().unwrap());
    drop(guard);
    assert_eq!(counts, Counts::default());
    result
}

/**
 * Inject a single recoverable reservation failure on the current thread.
 */
pub(super) fn fail_next_reservation<T>(operation: impl FnOnce() -> T) -> T {
    FAIL_NEXT.with(|flag| flag.set(true));
    let result = operation();
    assert!(!FAIL_NEXT.with(|flag| flag.replace(false)));
    result
}
