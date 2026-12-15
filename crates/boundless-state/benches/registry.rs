use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::mem::{align_of, size_of};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Barrier};
use std::thread;
use std::time::Instant;

use boundless_state::{Batch, Handle, Registry};
use serde::Serialize;

// Allocation tracking is confined to this benchmark binary.
struct TrackingAllocator;

static LIVE_BYTES: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for TrackingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() {
            LIVE_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
        }
        pointer
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc_zeroed(layout) };
        if !pointer.is_null() {
            LIVE_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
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
            if new_size >= layout.size() {
                LIVE_BYTES.fetch_add(new_size - layout.size(), Ordering::Relaxed);
            } else {
                LIVE_BYTES.fetch_sub(layout.size() - new_size, Ordering::Relaxed);
            }
        }
        new_pointer
    }
}

#[global_allocator]
static ALLOCATOR: TrackingAllocator = TrackingAllocator;

fn live_bytes() -> usize {
    LIVE_BYTES.load(Ordering::Relaxed)
}

fn median(mut values: Vec<f64>) -> f64 {
    values.sort_by(f64::total_cmp);
    let middle = values.len() / 2;
    if values.len().is_multiple_of(2) {
        (values[middle - 1] + values[middle]) / 2.0
    } else {
        values[middle]
    }
}

fn measure_ns<F: FnMut()>(runs: usize, iterations: usize, mut operation: F) -> f64 {
    for _ in 0..2 {
        for _ in 0..iterations {
            operation();
        }
    }
    let mut samples = Vec::with_capacity(runs);
    for _ in 0..runs {
        let start = Instant::now();
        for _ in 0..iterations {
            operation();
        }
        samples.push(start.elapsed().as_secs_f64() * 1e9 / iterations as f64);
    }
    median(samples)
}

#[derive(Clone, Serialize)]
struct Payload {
    position: f64,
    velocity: f64,
    flags: u64,
    label: String,
}

fn legacy_workloads() {
    for node_count in [100, 1_000, 10_000] {
        let start = Instant::now();
        let registry = Registry::new();
        let mut handles = Vec::with_capacity(node_count);
        for index in 0..node_count {
            handles.push(
                registry
                    .register(&format!("/machine/axes/X{index}/actual"), index as f64)
                    .unwrap(),
            );
        }
        let registration = start.elapsed();

        let observers: Vec<_> = (0..16).map(|_| registry.observer()).collect();
        let start = Instant::now();
        for observer in &observers {
            let snapshot = observer.observe(&["/machine".into()]).unwrap();
            black_box(serde_json::to_vec(&snapshot).unwrap());
        }
        let sixteen_observer_snapshots_and_serialization = start.elapsed();

        let start = Instant::now();
        for (index, handle) in handles.iter().enumerate() {
            let mut transaction = registry.transaction();
            transaction.set(handle, index as f64 + 0.25).unwrap();
            transaction.commit().unwrap();
        }
        let updates = start.elapsed();

        let observer = registry.observer();
        let _ = observer.observe(&["/machine".into()]).unwrap();
        let start = Instant::now();
        for iteration in 0..100 {
            let mut transaction = registry.transaction();
            transaction
                .set(&handles[0], 88.25 + iteration as f64)
                .unwrap();
            transaction.commit().unwrap();
            black_box(observer.poll().unwrap());
        }
        let change_batch = start.elapsed();
        let start = Instant::now();
        for iteration in 0..100 {
            let mut transaction = registry.transaction();
            for handle in &handles[..16] {
                transaction.set(handle, iteration as f64).unwrap();
            }
            transaction.commit().unwrap();
        }
        let multi = start.elapsed();
        let start = Instant::now();
        for observer in &observers {
            let batch = observer.poll().unwrap();
            assert_eq!(batch.payload.len(), node_count);
            black_box(serde_json::to_vec(&batch).unwrap());
        }
        let slow = start.elapsed();
        println!(
            "legacy nodes={node_count} register={registration:?} update_each={updates:?} 100_change_batches={change_batch:?} 100_transactions_of_16={multi:?} 16_snapshots_plus_json={sixteen_observer_snapshots_and_serialization:?} 16_slow_observers_plus_json={slow:?}"
        );
    }
}

fn memory_workloads() {
    let baseline_live = live_bytes();
    {
        let registry = Registry::new();
        for index in 0..10_000 {
            black_box(
                registry
                    .register(&format!("/mem/leaf{index}"), index as f64)
                    .unwrap(),
            );
        }
        println!(
            "memory 10000 f64 leaves: {} bytes",
            live_bytes().saturating_sub(baseline_live)
        );
    }
    println!(
        "memory 10000 f64 leaves after drop: {} bytes",
        live_bytes().saturating_sub(baseline_live)
    );

    let baseline_live = live_bytes();
    {
        let registry = Registry::new();
        for index in 0..1_000 {
            black_box(
                registry
                    .register(
                        &format!("/mem/leaf{index}"),
                        format!("state-value-{index:04}-padding-padding"),
                    )
                    .unwrap(),
            );
        }
        println!(
            "memory 1000 string leaves: {} bytes",
            live_bytes().saturating_sub(baseline_live)
        );
    }
    println!(
        "memory 1000 string leaves after drop: {} bytes",
        live_bytes().saturating_sub(baseline_live)
    );
}

fn transaction_workloads() {
    let registry = Registry::new();
    let mut handles = Vec::with_capacity(10_000);
    for index in 0..10_000 {
        handles.push(
            registry
                .register(&format!("/bench/leaf{index}"), 0.0_f64)
                .unwrap(),
        );
    }

    for batch in [1_usize, 16, 64] {
        let iterations = match batch {
            1 => 1_000,
            16 => 300,
            _ => 100,
        };
        let mut value = 1.0_f64;
        let ns = measure_ns(3, iterations, || {
            let mut tx = registry.transaction();
            let start = (value as usize) % (handles.len() - batch);
            for handle in &handles[start..start + batch] {
                tx.set(handle, value).unwrap();
            }
            tx.commit().unwrap();
            value += 1.0;
        });
        println!(
            "tx f64 batch={batch}: {ns:.1} ns/tx, {:.1} ns/leaf",
            ns / batch as f64
        );
    }

    let payload_registry = Registry::new();
    let payload_handles: Vec<Handle<Payload>> = (0..1_000)
        .map(|index| {
            payload_registry
                .register(
                    &format!("/payload/leaf{index}"),
                    Payload {
                        position: 0.0,
                        velocity: 0.0,
                        flags: index as u64,
                        label: format!("payload-{index:04}-label"),
                    },
                )
                .unwrap()
        })
        .collect();
    let mut sequence = 1_u64;
    let payload_ns = measure_ns(3, 150, || {
        let mut tx = payload_registry.transaction();
        for offset in 0..16 {
            let index = (sequence as usize + offset) % payload_handles.len();
            tx.set(
                &payload_handles[index],
                Payload {
                    position: sequence as f64 * 0.25,
                    velocity: sequence as f64 * 0.125,
                    flags: sequence,
                    label: format!("payload-{sequence:08}-updated"),
                },
            )
            .unwrap();
        }
        tx.commit().unwrap();
        sequence += 1;
    });
    println!(
        "tx struct batch=16: {payload_ns:.1} ns/tx, {:.1} ns/leaf",
        payload_ns / 16.0
    );
}

fn read_and_observer_workloads() {
    let registry = Registry::new();
    let mut group_handles = Vec::new();
    for group in 0..100 {
        for leaf in 0..100 {
            let handle = registry
                .register(
                    &format!("/tree/group{group}/leaf{leaf}"),
                    (group * 100 + leaf) as f64,
                )
                .unwrap();
            if group == 0 {
                group_handles.push(handle);
            }
        }
    }
    let small_subtree_ns = measure_ns(3, 30, || {
        black_box(registry.read("/tree/group0").unwrap());
    });
    println!("subtree read 100 of 10000 leaves: {small_subtree_ns:.1} ns/call");
    let root_ns = measure_ns(3, 5, || {
        black_box(registry.read("/tree").unwrap());
    });
    println!("subtree read 10000 leaves: {root_ns:.1} ns/call");
    let leaf_ns = measure_ns(3, 5_000, || {
        black_box(registry.read("/tree/group50/leaf50").unwrap());
    });
    println!("leaf read: {leaf_ns:.1} ns/call");
    let paths: Vec<String> = (0..16)
        .map(|index| format!("/tree/group{}/leaf{}", index * 5, index * 3))
        .collect();
    let many_ns = measure_ns(3, 500, || {
        black_box(registry.read_many(&paths).unwrap());
    });
    println!("read_many 16 leaves: {many_ns:.1} ns/call");

    let observer = registry.observer();
    let roots = vec!["/tree/group0".to_string()];
    let observe_ns = measure_ns(3, 30, || {
        black_box(observer.observe(&roots).unwrap());
    });
    println!("observe snapshot 100 leaves: {observe_ns:.1} ns/call");
    let poll_noop_ns = measure_ns(3, 5_000, || {
        let batch = observer.poll().unwrap();
        assert!(batch.payload.is_empty() && batch.removed.is_empty());
    });
    println!("poll unchanged: {poll_noop_ns:.1} ns/call");
    let mut poll_total = 0.0;
    let mut poll_count = 0_usize;
    for iteration in 101..=300_u64 {
        let mut tx = registry.transaction();
        for handle in &group_handles[..16] {
            tx.set(handle, iteration as f64).unwrap();
        }
        tx.commit().unwrap();
        let start = Instant::now();
        let batch = observer.poll().unwrap();
        poll_total += start.elapsed().as_secs_f64() * 1e9;
        poll_count += 1;
        assert_eq!(batch.payload.len(), 16);
    }
    println!(
        "poll 16 changed leaves: {:.1} ns/call",
        poll_total / poll_count as f64
    );
}

fn contention_workloads() {
    for readers in [0_usize, 1, 4] {
        let mut writer_samples = Vec::new();
        let mut reader_samples = Vec::new();
        for _ in 0..3 {
            let registry = Registry::new();
            let handles: Vec<Handle<f64>> = (0..256)
                .map(|index| {
                    registry
                        .register(&format!("/contention/leaf{index}"), 0.0_f64)
                        .unwrap()
                })
                .collect();
            let stop = Arc::new(AtomicBool::new(false));
            let barrier = Arc::new(Barrier::new(readers + 1));
            let read_count = Arc::new(AtomicUsize::new(0));
            let mut reader_threads = Vec::new();
            for _ in 0..readers {
                let registry = registry.clone();
                let stop = Arc::clone(&stop);
                let barrier = Arc::clone(&barrier);
                let read_count = Arc::clone(&read_count);
                reader_threads.push(thread::spawn(move || {
                    barrier.wait();
                    let mut local = 0_usize;
                    while !stop.load(Ordering::Relaxed) {
                        black_box(registry.read("/contention/leaf0").unwrap());
                        local += 1;
                    }
                    read_count.fetch_add(local, Ordering::Relaxed);
                }));
            }
            let transactions = 5_000_usize;
            barrier.wait();
            let start = Instant::now();
            for iteration in 0..transactions {
                let mut tx = registry.transaction();
                let base = (iteration * 16) % 256;
                for offset in 0..16 {
                    tx.set(&handles[(base + offset) % 256], iteration as f64)
                        .unwrap();
                }
                tx.commit().unwrap();
            }
            let elapsed = start.elapsed().as_secs_f64();
            stop.store(true, Ordering::Relaxed);
            for thread in reader_threads {
                thread.join().unwrap();
            }
            writer_samples.push(transactions as f64 / elapsed);
            reader_samples.push(read_count.load(Ordering::Relaxed) as f64 / elapsed);
        }
        println!(
            "contention readers={readers}: writer={:.0} tx/s, reader={:.0} reads/s",
            median(writer_samples),
            median(reader_samples)
        );
    }
}

fn main() {
    println!(
        "layout Registry={}/{} Handle_f64={}/{} Handle_string={}/{} Batch={}/{}",
        size_of::<Registry>(),
        align_of::<Registry>(),
        size_of::<Handle<f64>>(),
        align_of::<Handle<f64>>(),
        size_of::<Handle<String>>(),
        align_of::<Handle<String>>(),
        size_of::<Batch>(),
        align_of::<Batch>(),
    );
    legacy_workloads();
    memory_workloads();
    transaction_workloads();
    read_and_observer_workloads();
    contention_workloads();
}
