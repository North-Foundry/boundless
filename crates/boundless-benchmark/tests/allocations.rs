//! Allocation instrumentation tests.

use std::alloc::{Layout, alloc_zeroed, dealloc};
use std::hint::black_box;

use boundless_benchmark::measurement::allocations::{
    AllocationTracker, CountingAllocator, counters, measure_operation, measure_operation_snapshot,
    reset_counters, snapshot,
};

#[global_allocator]
static GLOBAL: CountingAllocator = CountingAllocator;

#[test]
fn counts_allocation_and_deallocation() {
    let (_, delta) = measure_operation(|| {
        let buffer = vec![1u64, 2, 3, 4];
        black_box(&buffer);
    });
    assert_eq!(delta.allocation_count, 1);
    assert!(delta.allocated_bytes >= 32);
    assert!(delta.deallocation_count >= 1);
    assert!(delta.deallocated_bytes >= 32);
}

#[test]
fn counts_reallocation_and_old_block_release() {
    let (_, delta) = measure_operation(|| {
        let mut buffer = Vec::with_capacity(4);
        buffer.push(1u8);
        buffer.reserve(1_024);
        black_box(&buffer);
    });
    assert!(delta.reallocation_count >= 1);
    assert!(delta.reallocated_bytes >= 1_024);
    assert!(delta.deallocation_count >= 1);
    assert!(delta.net_requested_bytes() >= 0);
}

#[test]
fn counts_zero_initialized_allocations() {
    let layout = Layout::from_size_align(64, 8).expect("layout");
    let (_, delta) = measure_operation(|| unsafe {
        let pointer = alloc_zeroed(layout);
        assert!(!pointer.is_null());
        black_box(pointer);
        dealloc(pointer, layout);
    });
    assert_eq!(delta.zero_initialized_count, 1);
    assert_eq!(delta.allocation_count, 1);
}

#[test]
fn measurements_are_isolated_and_reset() {
    let _ = measure_operation(|| {
        let buffer = vec![0u8; 16];
        black_box(buffer);
    });
    assert_eq!(counters().allocation_count, 1);
    reset_counters();
    assert_eq!(counters().allocation_count, 0);
    let (_, delta) = measure_operation(|| black_box(0u64));
    assert_eq!(delta.allocation_count, 0);
    assert_eq!(delta.deallocation_count, 0);
}

#[test]
fn disabling_after_panic_prevents_contamination() {
    let result = std::panic::catch_unwind(|| {
        let _ = measure_operation(|| -> u64 { panic!("expected test panic") });
    });
    assert!(result.is_err());
    let (_, delta) = measure_operation(|| {
        let buffer = vec![0u8; 8];
        black_box(buffer);
    });
    assert_eq!(delta.allocation_count, 1);
}

#[test]
fn tracker_records_live_bytes_peak_and_baseline_relative_growth() {
    let tracker = AllocationTracker::start();
    let before = tracker.mark_baseline();
    let mut persistent = Vec::with_capacity(128);
    persistent.push(1_u8);
    let after_first = tracker.snapshot_since(&before);
    assert!(after_first.current_bytes >= 128);
    assert!(after_first.peak_bytes >= 128);
    assert_eq!(after_first.counters.allocation_count, 1);

    let baseline = tracker.mark_baseline();
    let mut temporary = Vec::with_capacity(256);
    temporary.push(1_u8);
    let during = tracker.snapshot_since(&baseline);
    assert!(during.current_bytes >= 256);
    assert!(during.peak_bytes >= 256);
    drop(temporary);
    let after_drop = tracker.snapshot_since(&baseline);
    assert_eq!(after_drop.current_bytes, 0);
    assert!(after_drop.peak_bytes >= 256);
    drop(persistent);
    let released = tracker.snapshot_since(&before);
    assert_eq!(released.current_bytes, 0);
}

#[test]
fn snapshot_operation_captures_peak_and_current_bytes() {
    let (buffer, observed) = measure_operation_snapshot(|| {
        let mut buffer = Vec::with_capacity(64);
        buffer.push(7_u8);
        black_box(&buffer);
        buffer
    });
    assert!(observed.current_bytes >= 64);
    assert!(observed.peak_bytes >= 64);
    assert!(snapshot().current_bytes >= 64);
    drop(buffer);
}

#[test]
fn shrinking_reallocations_reduce_live_bytes_without_reducing_peak() {
    let (buffer, observed) = measure_operation_snapshot(|| {
        let mut buffer = Vec::with_capacity(128);
        buffer.push(1_u8);
        buffer.shrink_to_fit();
        black_box(&buffer);
        buffer
    });
    assert!(observed.counters.reallocation_count >= 1);
    assert!(observed.peak_bytes >= 128);
    assert!(observed.current_bytes <= observed.peak_bytes as i64);
    drop(buffer);
}

#[test]
fn baseline_preserves_prebaseline_allocations_and_reports_release_without_false_peak() {
    let tracker = AllocationTracker::start();
    let mut persistent = Vec::with_capacity(200);
    persistent.push(1_u8);
    let baseline = tracker.mark_baseline();
    let live = persistent.capacity();
    drop(persistent);
    let after_release = tracker.snapshot_since(&baseline);
    assert_eq!(after_release.current_bytes, -(live as i64));
    assert_eq!(after_release.peak_bytes, 0);
    let mut transient = Vec::with_capacity(50);
    transient.push(1_u8);
    let after_alloc = tracker.snapshot_since(&baseline);
    assert_eq!(after_alloc.current_bytes, 50 - live as i64);
    assert_eq!(after_alloc.peak_bytes, 0);
    drop(transient);
}
