//! Isolated allocation counting around measured operations.
//!
//! Counters are thread-local: only allocations performed by the measurement
//! thread while instrumentation is enabled are observed. The standard
//! allocator remains the backing allocator, and the disabled path is a single
//! thread-local boolean check. Allocation measurement runs in separate loops
//! from latency measurement and is never used to adjust timing values.
//!
//! `AllocationTracker` additionally observes the high-water mark of requested
//! bytes since its start or most recent baseline. `current_bytes` is signed:
//! a deallocation without a tracked allocation can make it negative. Peaks are
//! floored at zero. Counters and live-byte arithmetic saturate instead of
//! wrapping. Failed allocation and reallocation calls are not counted.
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

use crate::measurement::sampling::{SamplingError, validate_plan};

/// Raw allocation counters for one thread.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AllocationCounters {
    /// Successful allocation requests, including reallocations.
    pub allocation_count: u64,
    /// Successful requests for zero initialized storage.
    pub zero_initialized_count: u64,
    /// Successful reallocations, also included in allocation_count.
    pub reallocation_count: u64,
    /// Released blocks, including the old blocks of reallocations.
    pub deallocation_count: u64,
    /// Bytes requested by successful allocations, excluding reallocations.
    pub allocated_bytes: u64,
    /// Full new sizes in bytes of successful reallocations.
    pub reallocated_bytes: u64,
    /// Bytes released, including old sizes of successful reallocations.
    pub deallocated_bytes: u64,
}

impl AllocationCounters {
    /// Return requested bytes minus released bytes, including reallocations.
    /// The sum and signed result saturate at their respective integer limits.
    pub fn net_requested_bytes(&self) -> i64 {
        let allocated = self.allocated_bytes.saturating_add(self.reallocated_bytes);
        let difference = i128::from(allocated) - i128::from(self.deallocated_bytes);
        difference.clamp(i128::from(i64::MIN), i128::from(i64::MAX)) as i64
    }

    /// Subtract an earlier snapshot from this one, saturating each counter at zero.
    /// Both snapshots should belong to the same tracking interval.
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

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct TrackingState {
    enabled: bool,
    counters: AllocationCounters,
    current_bytes: i64,
    peak_bytes: i64,
}

thread_local! {
    static STATE: Cell<TrackingState> = const { Cell::new(TrackingState {
        enabled: false,
        counters: AllocationCounters {
            allocation_count: 0,
            zero_initialized_count: 0,
            reallocation_count: 0,
            deallocation_count: 0,
            allocated_bytes: 0,
            reallocated_bytes: 0,
            deallocated_bytes: 0,
        },
        current_bytes: 0,
        peak_bytes: 0,
    }) };
}

/// A baseline captured from an active allocation tracker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AllocationBaseline {
    counters: AllocationCounters,
    current_bytes: i64,
}

/// Allocation activity and live-byte high-water observation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AllocationSnapshot {
    /// Allocation activity observed during the tracked interval.
    pub counters: AllocationCounters,
    /// Requested bytes allocated minus released since the baseline.
    pub current_bytes: i64,
    /// Maximum requested bytes above the baseline during the interval.
    pub peak_bytes: u64,
}

impl AllocationSnapshot {
    /// Return allocation requests per operation, counting reallocations too.
    /// A zero operation count is treated as one.
    pub fn allocations_per_operation(&self, operations: u64) -> f64 {
        self.counters.allocation_count as f64 / operations.max(1) as f64
    }

    /// Return requested bytes per operation, including full reallocation sizes.
    /// A zero operation count is treated as one.
    pub fn bytes_per_operation(&self, operations: u64) -> f64 {
        self.counters
            .allocated_bytes
            .saturating_add(self.counters.reallocated_bytes) as f64
            / operations.max(1) as f64
    }
}

/// A counting global allocator wrapping the platform allocator.
///
/// Install once as the executable's global allocator to observe requests while
/// tracking is enabled on the calling thread. Allocation failures are not counted.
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

/// Execute one operation with allocation counting enabled and return the
/// observed counter delta. The guard disables counting on panic.
pub fn measure_operation<T>(operation: impl FnOnce() -> T) -> (T, AllocationCounters) {
    let (value, snapshot) = measure_operation_snapshot(operation);
    (value, snapshot.counters)
}

/// Execute one operation and return its counter, live-byte, and peak-byte
/// observations. Baseline state is reset immediately before the operation.
pub fn measure_operation_snapshot<T>(operation: impl FnOnce() -> T) -> (T, AllocationSnapshot) {
    ensure_thread_local_initialized();
    let guard = MeasurementGuard::start();
    let value = operation();
    let snapshot = guard.finish();
    (value, snapshot)
}

/// Warm an operation outside instrumentation, then collect aggregate allocation
/// activity, live-byte delta, and peak growth over the measured iterations.
pub fn sample_allocations<F: FnMut()>(
    warmup_operations: u64,
    iterations: u64,
    mut operation: F,
) -> Result<AllocationSnapshot, SamplingError> {
    validate_plan(warmup_operations, iterations, 1)?;
    for _ in 0..warmup_operations {
        operation();
    }
    let ((), snapshot) = measure_operation_snapshot(|| {
        for _ in 0..iterations {
            operation();
        }
    });
    Ok(snapshot)
}

/// Clear the calling thread's counters and live and peak bytes.
///
/// The enabled state is preserved; resetting during a measurement discards
/// its observations.
pub fn reset_counters() {
    STATE.with(|cell| {
        let enabled = cell.get().enabled;
        cell.set(TrackingState {
            enabled,
            ..TrackingState::default()
        });
    });
}

/// Return the calling thread's current counters without changing them.
pub fn counters() -> AllocationCounters {
    STATE.with(|cell| cell.get().counters)
}

/// Return the calling thread's counter, live-byte, and peak snapshot.
pub fn snapshot() -> AllocationSnapshot {
    STATE.with(|cell| snapshot_of(cell.get()))
}

/// Report whether allocation counting is enabled on the calling thread.
pub fn is_enabled() -> bool {
    STATE.with(|cell| cell.get().enabled)
}

/// Enable allocation tracking for a fixture or measurement scope.
///
/// A benchmark executable installs `CountingAllocator` as its global allocator
/// once. This guard only controls the calling thread; allocations on other
/// threads are never attributed to synchronous measured operations. Keep the
/// guard on its originating thread until it is dropped. Starting another
/// tracker or measurement on that thread resets the counters and can disable
/// the outer interval when the inner guard is dropped.
pub struct AllocationTracker {
    _guard: MeasurementGuard,
}

impl AllocationTracker {
    /// Start a fresh tracked interval on the calling thread.
    pub fn start() -> Self {
        ensure_thread_local_initialized();
        Self {
            _guard: MeasurementGuard::start(),
        }
    }

    /// Return cumulative observations since this tracker started.
    pub fn snapshot(&self) -> AllocationSnapshot {
        snapshot()
    }

    /// Record a baseline and restart peak tracking at the current live size.
    /// Allocations that remain live from before the baseline are preserved in
    /// the signed current-byte delta.
    pub fn mark_baseline(&self) -> AllocationBaseline {
        STATE.with(|cell| {
            let mut state = cell.get();
            let baseline = AllocationBaseline {
                counters: state.counters,
                current_bytes: state.current_bytes,
            };
            state.peak_bytes = state.current_bytes;
            cell.set(state);
            baseline
        })
    }

    /// Return activity and peak growth relative to a baseline.
    /// Use a baseline from this interval; marking another baseline restarts
    /// peak tracking and can discard earlier high water observations.
    pub fn snapshot_since(&self, baseline: &AllocationBaseline) -> AllocationSnapshot {
        let state = STATE.with(Cell::get);
        let peak_delta = state.peak_bytes.saturating_sub(baseline.current_bytes);
        AllocationSnapshot {
            counters: state.counters.delta_from(&baseline.counters),
            current_bytes: state.current_bytes.saturating_sub(baseline.current_bytes),
            peak_bytes: u64::try_from(peak_delta.max(0)).unwrap_or(u64::MAX),
        }
    }
}

struct MeasurementGuard {
    active: bool,
}

impl MeasurementGuard {
    fn start() -> Self {
        reset_counters();
        STATE.with(|cell| {
            let mut state = cell.get();
            state.enabled = true;
            cell.set(state);
        });
        Self { active: true }
    }

    fn finish(mut self) -> AllocationSnapshot {
        let snapshot = snapshot();
        self.disable();
        snapshot
    }

    fn disable(&mut self) {
        if self.active {
            STATE.with(|cell| {
                let mut state = cell.get();
                state.enabled = false;
                cell.set(state);
            });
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
    STATE.with(|cell| {
        let mut state = cell.get();
        state.counters.allocation_count = state.counters.allocation_count.saturating_add(1);
        if zeroed {
            state.counters.zero_initialized_count =
                state.counters.zero_initialized_count.saturating_add(1);
        }
        state.counters.allocated_bytes = state
            .counters
            .allocated_bytes
            .saturating_add(u64::try_from(size).unwrap_or(u64::MAX));
        state.current_bytes = state.current_bytes.saturating_add(as_i64(size));
        update_peak(&mut state);
        cell.set(state);
    });
}

fn record_dealloc(size: usize) {
    STATE.with(|cell| {
        let mut state = cell.get();
        state.counters.deallocation_count = state.counters.deallocation_count.saturating_add(1);
        state.counters.deallocated_bytes = state
            .counters
            .deallocated_bytes
            .saturating_add(u64::try_from(size).unwrap_or(u64::MAX));
        state.current_bytes = state.current_bytes.saturating_sub(as_i64(size));
        cell.set(state);
    });
}

fn record_realloc(old_size: usize, new_size: usize) {
    STATE.with(|cell| {
        let mut state = cell.get();
        state.counters.allocation_count = state.counters.allocation_count.saturating_add(1);
        state.counters.reallocation_count = state.counters.reallocation_count.saturating_add(1);
        state.counters.reallocated_bytes = state
            .counters
            .reallocated_bytes
            .saturating_add(u64::try_from(new_size).unwrap_or(u64::MAX));
        state.counters.deallocation_count = state.counters.deallocation_count.saturating_add(1);
        state.counters.deallocated_bytes = state
            .counters
            .deallocated_bytes
            .saturating_add(u64::try_from(old_size).unwrap_or(u64::MAX));
        let difference = i128::from(as_i64(new_size)) - i128::from(as_i64(old_size));
        state.current_bytes = clamp_i128_to_i64(i128::from(state.current_bytes) + difference);
        update_peak(&mut state);
        cell.set(state);
    });
}

#[inline]
fn tracking() -> bool {
    STATE.with(|cell| cell.get().enabled)
}

fn ensure_thread_local_initialized() {
    STATE.with(|_| {});
}

fn snapshot_of(state: TrackingState) -> AllocationSnapshot {
    AllocationSnapshot {
        counters: state.counters,
        current_bytes: state.current_bytes,
        peak_bytes: u64::try_from(state.peak_bytes.max(0)).unwrap_or(u64::MAX),
    }
}

fn update_peak(state: &mut TrackingState) {
    state.peak_bytes = state.peak_bytes.max(state.current_bytes);
}

fn as_i64(size: usize) -> i64 {
    i64::try_from(size).unwrap_or(i64::MAX)
}

fn clamp_i128_to_i64(value: i128) -> i64 {
    value.clamp(i128::from(i64::MIN), i128::from(i64::MAX)) as i64
}
