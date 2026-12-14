//! Thread-local requested heap accounting for the standalone baseline example.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use serde::Serialize;

#[derive(Clone, Copy, Default, PartialEq, Eq, Serialize)]
pub(super) struct Heap {
    allocations: u64,
    zeroed_allocations: u64,
    reallocations: u64,
    deallocations: u64,
    allocated_bytes: u64,
    reallocated_bytes: u64,
    deallocated_bytes: u64,
    net_requested_bytes: i64,
    peak_requested_growth_bytes: i64,
}

impl Heap {
    /**
     * Record requested live growth relative to entry and update its high-water mark.
     */
    fn change(&mut self, added: usize, removed: usize) {
        self.net_requested_bytes += added as i64 - removed as i64;
        self.peak_requested_growth_bytes = self
            .peak_requested_growth_bytes
            .max(self.net_requested_bytes);
    }

    /**
     * Return the requested bytes above the final live total at the allocation peak.
     */
    pub(super) fn peak_above_return(self) -> i64 {
        self.peak_requested_growth_bytes - self.net_requested_bytes
    }

    /**
     * Combine successive phases while preserving the requested live high-water mark.
     */
    pub(super) fn append(&mut self, phase: Self) {
        self.peak_requested_growth_bytes = self
            .peak_requested_growth_bytes
            .max(self.net_requested_bytes + phase.peak_requested_growth_bytes);
        self.net_requested_bytes += phase.net_requested_bytes;
        self.allocations += phase.allocations;
        self.zeroed_allocations += phase.zeroed_allocations;
        self.reallocations += phase.reallocations;
        self.deallocations += phase.deallocations;
        self.allocated_bytes += phase.allocated_bytes;
        self.reallocated_bytes += phase.reallocated_bytes;
        self.deallocated_bytes += phase.deallocated_bytes;
    }

    /**
     * Return the requested live change across observations.
     */
    pub(super) fn net(self) -> i64 {
        self.net_requested_bytes
    }
}

thread_local! {
    static TRACKING: Cell<Option<Heap>> = const { Cell::new(None) };
}

struct Tracking;

impl Drop for Tracking {
    /**
     * Disable counting on scope exit, including unwinding.
     */
    fn drop(&mut self) {
        TRACKING.with(|slot| slot.set(None));
    }
}

/**
 * Observe one non-nested operation without making allocator callback allocations.
 */
pub(super) fn measure<T>(operation: impl FnOnce() -> T) -> (T, Heap) {
    TRACKING.with(|slot| {
        assert!(slot.get().is_none());
        slot.set(Some(Heap::default()));
    });
    let _tracking = Tracking;
    let result = operation();
    (result, TRACKING.with(|slot| slot.take().unwrap()))
}

/**
 * Update the current scope when tracking is active on this thread.
 */
#[inline]
fn record(update: impl FnOnce(&mut Heap)) {
    let _ = TRACKING.try_with(|slot| {
        if let Some(mut heap) = slot.get() {
            update(&mut heap);
            slot.set(Some(heap));
        }
    });
}

struct CountingSystem;

#[global_allocator]
static ALLOCATOR: CountingSystem = CountingSystem;

// SAFETY: Each request is forwarded unchanged to System. Thread-local accounting
// does not allocate and follows successful requests only.
unsafe impl GlobalAlloc for CountingSystem {
    /**
     * Forward the allocation and count its successful request.
     */
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() {
            record(|heap| {
                heap.allocations += 1;
                heap.allocated_bytes += layout.size() as u64;
                heap.change(layout.size(), 0);
            });
        }
        pointer
    }

    /**
     * Forward the zeroed allocation and count its successful request.
     */
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc_zeroed(layout) };
        if !pointer.is_null() {
            record(|heap| {
                heap.allocations += 1;
                heap.zeroed_allocations += 1;
                heap.allocated_bytes += layout.size() as u64;
                heap.change(layout.size(), 0);
            });
        }
        pointer
    }

    /**
     * Forward destruction and account for the original requested layout.
     */
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        record(|heap| {
            heap.deallocations += 1;
            heap.deallocated_bytes += layout.size() as u64;
            heap.change(0, layout.size());
        });
        unsafe { System.dealloc(pointer, layout) };
    }

    /**
     * Account for a successful reallocation as one old layout replaced by a new one.
     */
    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let resized = unsafe { System.realloc(pointer, layout, new_size) };
        if !resized.is_null() {
            record(|heap| {
                heap.allocations += 1;
                heap.reallocations += 1;
                heap.deallocations += 1;
                heap.reallocated_bytes += new_size as u64;
                heap.deallocated_bytes += layout.size() as u64;
                heap.change(new_size, layout.size());
            });
        }
        resized
    }
}
