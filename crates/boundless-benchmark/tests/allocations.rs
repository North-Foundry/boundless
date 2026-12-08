//! Allocation instrumentation tests.

use std::alloc::{Layout, alloc_zeroed, dealloc};
use std::hint::black_box;

use boundless_benchmark::measurement::allocations::{counters, measure_operation, reset_counters};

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
