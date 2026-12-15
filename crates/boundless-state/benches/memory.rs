use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicUsize, Ordering};

use boundless_state::{Handle, Registry};

// Allocation accounting is isolated in this benchmark binary from latency measurement.
struct TrackingAllocator;

static LIVE_BYTES: AtomicUsize = AtomicUsize::new(0);
static PEAK_BYTES: AtomicUsize = AtomicUsize::new(0);
static ALLOCATION_CALLS: AtomicUsize = AtomicUsize::new(0);
static ALLOCATED_BYTES: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for TrackingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() {
            ALLOCATION_CALLS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
            let live = LIVE_BYTES.fetch_add(layout.size(), Ordering::Relaxed) + layout.size();
            PEAK_BYTES.fetch_max(live, Ordering::Relaxed);
        }
        pointer
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc_zeroed(layout) };
        if !pointer.is_null() {
            ALLOCATION_CALLS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
            let live = LIVE_BYTES.fetch_add(layout.size(), Ordering::Relaxed) + layout.size();
            PEAK_BYTES.fetch_max(live, Ordering::Relaxed);
        }
        pointer
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) };
        LIVE_BYTES.fetch_sub(layout.size(), Ordering::Relaxed);
    }

    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let new_pointer = unsafe { System.realloc(pointer, layout, new_size) };
        if !new_pointer.is_null() {
            ALLOCATION_CALLS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(new_size, Ordering::Relaxed);
            let live = if new_size >= layout.size() {
                LIVE_BYTES.fetch_add(new_size - layout.size(), Ordering::Relaxed) + new_size
                    - layout.size()
            } else {
                LIVE_BYTES.fetch_sub(layout.size() - new_size, Ordering::Relaxed)
                    - (layout.size() - new_size)
            };
            PEAK_BYTES.fetch_max(live, Ordering::Relaxed);
        }
        new_pointer
    }
}

#[global_allocator]
static ALLOCATOR: TrackingAllocator = TrackingAllocator;

/**
 * Return currently live requested heap bytes.
 */
fn live_bytes() -> usize {
    LIVE_BYTES.load(Ordering::Relaxed)
}

/**
 * Reset the peak-live counter to the current live byte count.
 */
fn reset_peak() {
    PEAK_BYTES.store(live_bytes(), Ordering::Relaxed);
}

/**
 * Return live bytes relative to a baseline without underflow.
 */
fn delta_bytes(baseline: usize) -> usize {
    live_bytes().saturating_sub(baseline)
}

/**
 * Return peak live bytes relative to a baseline without underflow.
 */
fn peak_delta(baseline: usize) -> usize {
    PEAK_BYTES.load(Ordering::Relaxed).saturating_sub(baseline)
}

/**
 * Measure median allocation calls and requested bytes per synchronous operation.
 */
fn measure_allocations<F: FnMut()>(iterations: usize, mut operation: F) -> (f64, f64) {
    for _ in 0..16 {
        operation();
    }
    let calls_before = ALLOCATION_CALLS.load(Ordering::Relaxed);
    let bytes_before = ALLOCATED_BYTES.load(Ordering::Relaxed);
    for _ in 0..iterations {
        operation();
    }
    let calls = ALLOCATION_CALLS.load(Ordering::Relaxed) - calls_before;
    let bytes = ALLOCATED_BYTES.load(Ordering::Relaxed) - bytes_before;
    (
        calls as f64 / iterations as f64,
        bytes as f64 / iterations as f64,
    )
}

/**
 * Measure retained and peak heap bytes for numeric and string leaf registries.
 */
fn registry_memory_workloads() {
    for (leaf_count, label, initial) in [
        (10_000_usize, "f64", None),
        (1_000, "string", Some("state-value-0000-padding-padding")),
    ] {
        let baseline = live_bytes();
        reset_peak();
        {
            let registry = Registry::new();
            for index in 0..leaf_count {
                let path = format!("/mem/leaf{index}");
                match initial {
                    Some(template) => {
                        black_box(
                            registry
                                .register(&path, template.replace("0000", &format!("{index:04}")))
                                .unwrap(),
                        );
                    }
                    None => {
                        black_box(registry.register(&path, index as f64).unwrap());
                    }
                }
            }
            let retained = delta_bytes(baseline);
            let peak = peak_delta(baseline);
            println!(
                "memory {leaf_count} {label} leaves: {retained} bytes live, {peak} bytes peak"
            );
            registry.remove("/mem").unwrap();
            let after_remove = delta_bytes(baseline);
            println!("memory {leaf_count} {label} leaves after remove: {after_remove} bytes live");
        }
        assert_eq!(
            delta_bytes(baseline),
            0,
            "{label} registry retained memory after drop"
        );
    }
}

/**
 * Measure retained observer state and verify that slow observers have a memory plateau.
 */
fn observer_memory_workloads() {
    let baseline = live_bytes();
    let registry = Registry::new();
    for index in 0..10_000 {
        black_box(
            registry
                .register(&format!("/observed/leaf{index}"), index as f64)
                .unwrap(),
        );
    }
    reset_peak();
    let before_observers = live_bytes();
    let observers: Vec<_> = (0..16).map(|_| registry.observer()).collect();
    for observer in &observers {
        black_box(observer.observe(&["/observed".into()]).unwrap());
    }
    let observers_live = delta_bytes(before_observers);
    let observers_peak = peak_delta(before_observers);
    println!(
        "memory 16 observers over 10000 leaves: {observers_live} bytes live, {observers_peak} bytes peak"
    );
    drop(observers);
    assert_eq!(
        delta_bytes(before_observers),
        0,
        "dropped observers retained memory"
    );

    let churn_registry = Registry::new();
    let handles: Vec<Handle<f64>> = (0..1_000)
        .map(|index| {
            churn_registry
                .register(&format!("/churn/leaf{index}"), 0.0_f64)
                .unwrap()
        })
        .collect();
    let observer = churn_registry.observer();
    observer.observe(&["/churn".into()]).unwrap();
    for iteration in 1..=16_u64 {
        let mut transaction = churn_registry.transaction();
        for handle in &handles[..16] {
            transaction.set(handle, iteration as f64).unwrap();
        }
        transaction.commit().unwrap();
        black_box(observer.poll().unwrap());
    }
    let plateau_before = live_bytes();
    reset_peak();
    for round in 1..=500_u64 {
        let mut transaction = churn_registry.transaction();
        for (offset, handle) in handles[..16].iter().enumerate() {
            transaction
                .set(handle, (round * 16 + offset as u64) as f64)
                .unwrap();
        }
        transaction.commit().unwrap();
        black_box(observer.poll().unwrap());
    }
    let plateau_after = live_bytes();
    assert_eq!(
        plateau_after, plateau_before,
        "slow observer memory did not plateau"
    );
    println!(
        "memory slow observer after 500x16 churn rounds: 0 bytes live growth, {} bytes peak",
        peak_delta(plateau_before)
    );
    drop(observer);
    drop(handles);
    drop(churn_registry);
    drop(registry);
    assert_eq!(
        delta_bytes(baseline),
        0,
        "observer benchmark retained memory"
    );
}

/**
 * Report allocation counts and requested bytes for steady-state and transaction operations.
 */
fn allocation_workloads() {
    let registry = Registry::new();
    let scalar = registry.register("/scalar", 42.0_f64).unwrap();
    let observer = registry.observer();
    observer.observe(&["/scalar".into()]).unwrap();
    black_box(registry.read("/scalar").unwrap());
    black_box(scalar.read(&registry).unwrap());
    black_box(observer.poll().unwrap());
    registry.transaction().commit().unwrap();

    let (calls, bytes) = measure_allocations(1_000, || {
        black_box(registry.read("/scalar").unwrap());
    });
    println!("alloc read f64 leaf: {calls:.2} calls, {bytes:.1} bytes");
    let (calls, bytes) = measure_allocations(1_000, || {
        black_box(scalar.read(&registry).unwrap());
    });
    println!("alloc typed f64 read: {calls:.2} calls, {bytes:.1} bytes");
    let (calls, bytes) = measure_allocations(1_000, || {
        black_box(observer.poll().unwrap());
    });
    println!("alloc unchanged poll: {calls:.2} calls, {bytes:.1} bytes");
    let (calls, bytes) = measure_allocations(1_000, || {
        registry.transaction().commit().unwrap();
    });
    println!("alloc empty commit: {calls:.2} calls, {bytes:.1} bytes");

    let paths: Vec<String> = (0..16).map(|index| format!("/scalar{}", index)).collect();
    let _handles: Vec<Handle<f64>> = paths
        .iter()
        .enumerate()
        .map(|(index, path)| registry.register(path, index as f64).unwrap())
        .collect();
    let (calls, bytes) = measure_allocations(500, || {
        black_box(registry.read_many(&paths).unwrap());
    });
    println!("alloc read_many 16 leaves: {calls:.2} calls, {bytes:.1} bytes");

    let mut next = 1.0_f64;
    let (calls, bytes) = measure_allocations(500, || {
        let mut transaction = registry.transaction();
        transaction.set(&scalar, next).unwrap();
        transaction.commit().unwrap();
        next += 1.0;
    });
    println!("alloc changed f64 transaction: {calls:.2} calls, {bytes:.1} bytes");

    let same = scalar.read(&registry).unwrap();
    let (calls, bytes) = measure_allocations(500, || {
        let mut transaction = registry.transaction();
        transaction.set(&scalar, same).unwrap();
        transaction.commit().unwrap();
    });
    println!("alloc unchanged f64 transaction: {calls:.2} calls, {bytes:.1} bytes");

    let contended_registry = Registry::new();
    let contended_handles: Vec<Handle<f64>> = (0..16)
        .map(|index| {
            contended_registry
                .register(&format!("/contended/leaf{index}"), 0.0_f64)
                .unwrap()
        })
        .collect();
    let mut calls = 0_usize;
    let mut bytes = 0_usize;
    for sequence in 1..=200_u64 {
        let value = sequence as f64;
        let mut staged = contended_registry.transaction();
        let mut preempt = contended_registry.transaction();
        for handle in &contended_handles {
            staged.set(handle, value + 0.5).unwrap();
            preempt.set(handle, value).unwrap();
        }
        preempt.commit().unwrap();
        let calls_before = ALLOCATION_CALLS.load(Ordering::Relaxed);
        let bytes_before = ALLOCATED_BYTES.load(Ordering::Relaxed);
        staged.commit().unwrap();
        calls += ALLOCATION_CALLS.load(Ordering::Relaxed) - calls_before;
        bytes += ALLOCATED_BYTES.load(Ordering::Relaxed) - bytes_before;
    }
    println!(
        "alloc contended-refresh batch=16: {:.2} calls/commit, {:.1} bytes/commit",
        calls as f64 / 200.0,
        bytes as f64 / 200.0
    );

    let registration_registry = Registry::new();
    let mut calls = 0_usize;
    let mut bytes = 0_usize;
    for index in 0..1_000 {
        let path = format!("/register/leaf{index}");
        let calls_before = ALLOCATION_CALLS.load(Ordering::Relaxed);
        let bytes_before = ALLOCATED_BYTES.load(Ordering::Relaxed);
        black_box(registration_registry.register(&path, index as f64).unwrap());
        calls += ALLOCATION_CALLS.load(Ordering::Relaxed) - calls_before;
        bytes += ALLOCATED_BYTES.load(Ordering::Relaxed) - bytes_before;
    }
    println!(
        "alloc register f64 leaf: {:.2} calls/leaf, {:.1} bytes/leaf",
        calls as f64 / 1_000.0,
        bytes as f64 / 1_000.0
    );
}

fn main() {
    println!("memory benchmark start");
    let baseline = live_bytes();
    registry_memory_workloads();
    observer_memory_workloads();
    allocation_workloads();
    assert_eq!(
        delta_bytes(baseline),
        0,
        "memory benchmark leaked live bytes"
    );
    println!("memory benchmark live bytes after cleanup: 0");
}
