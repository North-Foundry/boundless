//! Isolated allocation counting around measured operations.
//!
//! Counters are thread-local: only allocations performed by the measurement
//! thread while instrumentation is enabled are observed. The standard
//! allocator remains the backing allocator, and the disabled path is a single
//! thread-local boolean check. Allocation measurement runs in separate loops
//! from latency measurement and is never used to adjust timing values.
//!
//! Reallocation contributes both to allocation and deallocation totals:
//! `allocation_count` includes every successful `alloc`, `alloc_zeroed`, and
//! `realloc`; `reallocation_count` is the `realloc` subset;
//! `reallocated_bytes` sums the requested new sizes; and the old block is
//! counted as one deallocation with its old size. A failed `realloc` leaves the
//! original block intact and contributes no event.
//!
//! These counters describe allocator requests, not resident memory, heap
//! fragmentation, or total process memory.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use serde::{Deserialize, Serialize};

/// Raw allocation counters for one thread.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AllocationCounters {
    pub allocation_count: u64,
    pub zero_initialized_count: u64,
    pub reallocation_count: u64,
    pub deallocation_count: u64,
    pub allocated_bytes: u64,
    pub reallocated_bytes: u64,
    pub deallocated_bytes: u64,
}

impl AllocationCounters {
    /**
     * Return requested bytes minus released bytes.
     */
    pub fn net_requested_bytes(&self) -> i64 {
        let allocated = self.allocated_bytes.saturating_add(self.reallocated_bytes);
        let difference = i128::from(allocated) - i128::from(self.deallocated_bytes);
        difference.clamp(i128::from(i64::MIN), i128::from(i64::MAX)) as i64
    }

    /**
     * Subtract an earlier snapshot from this one.
     */
    pub fn delta_from(&self, earlier: &Self) -> Self {
        Self {
            allocation_count: self
                .allocation_count
                .saturating_sub(earlier.allocation_count),
            zero_initialized_count: self
                .zero_initialized_count
                .saturating_sub(earlier.zero_initialized_count),
            reallocation_count: self
                .reallocation_count
                .saturating_sub(earlier.reallocation_count),
            deallocation_count: self
                .deallocation_count
                .saturating_sub(earlier.deallocation_count),
            allocated_bytes: self.allocated_bytes.saturating_sub(earlier.allocated_bytes),
            reallocated_bytes: self
                .reallocated_bytes
                .saturating_sub(earlier.reallocated_bytes),
            deallocated_bytes: self
                .deallocated_bytes
                .saturating_sub(earlier.deallocated_bytes),
        }
    }
}

thread_local! {
    static ENABLED: Cell<bool> = const { Cell::new(false) };
    static COUNTERS: Cell<AllocationCounters> = const { Cell::new(AllocationCounters {
        allocation_count: 0,
        zero_initialized_count: 0,
        reallocation_count: 0,
        deallocation_count: 0,
        allocated_bytes: 0,
        reallocated_bytes: 0,
        deallocated_bytes: 0,
    }) };
}

/// A counting global allocator wrapping the platform allocator.
pub struct CountingAllocator;

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc(layout) };
        if tracking() && !pointer.is_null() {
            record_alloc(layout.size(), false);
        }
        pointer
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc_zeroed(layout) };
        if tracking() && !pointer.is_null() {
            record_alloc(layout.size(), true);
        }
        pointer
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        if tracking() {
            record_dealloc(layout.size());
        }
        unsafe { System.dealloc(pointer, layout) };
    }

    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let resized = unsafe { System.realloc(pointer, layout, new_size) };
        if tracking() && !resized.is_null() {
            record_realloc(layout.size(), new_size);
        }
        resized
    }
}

/**
 * Execute one operation with allocation counting enabled and return the
 * observed counter delta. The guard disables counting on panic.
 */
pub fn measure_operation<T>(operation: impl FnOnce() -> T) -> (T, AllocationCounters) {
    // Force thread-local initialization before measurement so the allocator
    // callback cannot be the first access to the slot.
    COUNTERS.with(|_| {});
    let guard = MeasurementGuard::start();
    let value = operation();
    let counters = guard.finish();
    (value, counters)
}

/**
 * Reset the calling thread's counters while measurement is disabled.
 */
pub fn reset_counters() {
    COUNTERS.with(|counters| counters.set(AllocationCounters::default()));
}

/**
 * Return the calling thread's current counters without changing them.
 */
pub fn counters() -> AllocationCounters {
    COUNTERS.with(Cell::get)
}

/**
 * Report whether allocation counting is enabled on the calling thread.
 */
pub fn is_enabled() -> bool {
    ENABLED.with(Cell::get)
}

struct MeasurementGuard {
    active: bool,
}

impl MeasurementGuard {
    fn start() -> Self {
        reset_counters();
        ENABLED.with(|enabled| enabled.set(true));
        Self { active: true }
    }

    fn finish(mut self) -> AllocationCounters {
        let counters = counters();
        self.disable();
        counters
    }

    fn disable(&mut self) {
        if self.active {
            ENABLED.with(|enabled| enabled.set(false));
            self.active = false;
        }
    }
}

impl Drop for MeasurementGuard {
    fn drop(&mut self) {
        self.disable();
    }
}

fn record_alloc(size: usize, zeroed: bool) {
    COUNTERS.with(|cell| {
        let mut counters = cell.get();
        counters.allocation_count = counters.allocation_count.saturating_add(1);
        if zeroed {
            counters.zero_initialized_count = counters.zero_initialized_count.saturating_add(1);
        }
        counters.allocated_bytes = counters
            .allocated_bytes
            .saturating_add(u64::try_from(size).unwrap_or(u64::MAX));
        cell.set(counters);
    });
}

fn record_dealloc(size: usize) {
    COUNTERS.with(|cell| {
        let mut counters = cell.get();
        counters.deallocation_count = counters.deallocation_count.saturating_add(1);
        counters.deallocated_bytes = counters
            .deallocated_bytes
            .saturating_add(u64::try_from(size).unwrap_or(u64::MAX));
        cell.set(counters);
    });
}

fn record_realloc(old_size: usize, new_size: usize) {
    COUNTERS.with(|cell| {
        let mut counters = cell.get();
        counters.allocation_count = counters.allocation_count.saturating_add(1);
        counters.reallocation_count = counters.reallocation_count.saturating_add(1);
        counters.reallocated_bytes = counters
            .reallocated_bytes
            .saturating_add(u64::try_from(new_size).unwrap_or(u64::MAX));
        counters.deallocation_count = counters.deallocation_count.saturating_add(1);
        counters.deallocated_bytes = counters
            .deallocated_bytes
            .saturating_add(u64::try_from(old_size).unwrap_or(u64::MAX));
        cell.set(counters);
    });
}

#[inline]
fn tracking() -> bool {
    ENABLED.with(Cell::get)
}
