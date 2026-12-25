//! Release stress of the production reactive worker under frequent publication.

#![cfg(not(debug_assertions))]

use boundless_benchmark::measurement::{
    allocations::{AllocationTracker, CountingAllocator},
    duration_ns,
};
use boundless_cnc::{Axis, Configuration, Controller, Limits};
use boundless_primitives::VirtualBus;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const WINDOW: u64 = 512;
const UPDATES: u64 = 2_000;
const TIMEOUT: Duration = Duration::from_secs(30);
const PERIOD: Duration = Duration::from_millis(1);
const STREAM_TIMEOUT_CYCLES: usize = 100;

/**
 * Shut down the worker even if setup or an assertion panics.
 */
struct Machine(Controller);

impl Drop for Machine {
    /**
     * Request shutdown without panicking during unwinding.
     */
    fn drop(&mut self) {
        let _ = self.0.try_shutdown();
    }
}

#[derive(Default)]
struct Observations {
    active: AtomicBool,
    cycles: AtomicU64,
    work_ns: AtomicU64,
    max_work_ns: AtomicU64,
    max_late_ns: AtomicU64,
    overruns: AtomicU64,
}

/**
 * Run one fresh controller. Heap instrumentation and timing use separate runs
 * because the counting allocator changes the cost of allocations.
 */
fn run(heap: bool) {
    let (send, receive) = crossbeam_channel::bounded(1);
    let observations = Arc::new(Observations::default());
    let observer = Arc::clone(&observations);
    let mut count = 0;
    let mut tracker: Option<AllocationTracker> = None;
    let machine = Machine(
        Controller::builder(
            Configuration {
                id: "stream-stress".into(),
                axes: vec![Axis {
                    id: "X".into(),
                    initial: 0.,
                }],
                limits: Limits {
                    velocity: 10.,
                    acceleration: 100.,
                    jerk: 1000.,
                    cycle: PERIOD,
                },
            },
            VirtualBus::default(),
            boundless_cnc::MotionConfig::Reactive { axis: 0 },
        )
        .cycle_timing(move |timing| {
            let last = if heap { WINDOW + 1 } else { WINDOW };
            if !observer.active.load(Ordering::Acquire) || count >= last {
                return;
            }
            if heap && count == 0 {
                // Tracking must start on the cyclic worker itself.
                tracker = Some(AllocationTracker::start());
            }
            count += 1;
            if !heap {
                let work = duration_ns(timing.finished.duration_since(timing.woke));
                let late = duration_ns(timing.woke.saturating_duration_since(timing.deadline));
                observer.work_ns.fetch_add(work, Ordering::Relaxed);
                observer.max_work_ns.fetch_max(work, Ordering::Relaxed);
                observer.max_late_ns.fetch_max(late, Ordering::Relaxed);
                if timing.finished >= timing.deadline + PERIOD {
                    observer.overruns.fetch_add(1, Ordering::Relaxed);
                }
            }
            if count == last && heap {
                let tracker = tracker.take().unwrap();
                let snapshot = tracker.snapshot();
                drop(tracker);
                send.try_send(snapshot).unwrap();
            }
            let measured = if heap { count - 1 } else { count };
            observer.cycles.store(measured, Ordering::Release);
        })
        .build()
        .unwrap(),
    );

    machine.0.start().unwrap();
    let stream = machine
        .0
        .reactive()
        .unwrap()
        .velocity_stream(STREAM_TIMEOUT_CYCLES)
        .unwrap();
    stream.publish(1.).unwrap();
    let producer_stream = stream.clone();
    drop(stream);
    let producer_observations = Arc::clone(&observations);
    let producer = thread::spawn(move || {
        let deadline = Instant::now() + TIMEOUT;
        let mut updates = 0;
        producer_observations.active.store(true, Ordering::Release);
        while updates < UPDATES || producer_observations.cycles.load(Ordering::Acquire) < WINDOW {
            assert!(
                Instant::now() < deadline,
                "producer timed out after {updates} updates"
            );
            let velocity = if updates.is_multiple_of(2) { 1. } else { 2. };
            producer_stream.publish(velocity).unwrap();
            updates += 1;
            if updates.is_multiple_of(256) {
                thread::yield_now();
            }
        }
        updates
    });
    let result = producer.join();
    // Shut down even if the producer failed.
    let shutdown = machine.0.try_shutdown();
    let updates = result.unwrap();
    shutdown.unwrap();
    let position = machine
        .0
        .registry()
        .read("/motion/axes/X/commanded")
        .unwrap()
        .as_f64()
        .unwrap();
    assert!(position > 0., "stream did not produce motion");
    assert!(updates >= UPDATES);
    assert_eq!(observations.cycles.load(Ordering::Acquire), WINDOW);
    if heap {
        let snapshot = receive.try_recv().unwrap();
        eprintln!("heap: updates={updates} cycles={WINDOW} snapshot={snapshot:?}");
        assert_eq!(snapshot.counters.allocation_count, 0);
        assert_eq!(snapshot.counters.deallocation_count, 0);
        assert_eq!(snapshot.counters.reallocation_count, 0);
    } else {
        eprintln!(
            "timing: updates={updates} cycles={WINDOW} mean_work_ns={} max_work_ns={} max_wake_late_ns={} overruns={}",
            observations.work_ns.load(Ordering::Relaxed) / WINDOW,
            observations.max_work_ns.load(Ordering::Relaxed),
            observations.max_late_ns.load(Ordering::Relaxed),
            observations.overruns.load(Ordering::Relaxed)
        );
    }
}

/**
 * Exercise the same workload with timing and heap measurement isolated.
 */
#[test]
#[ignore = "run with cargo test --release --test stream_stress -- --ignored --nocapture"]
fn frequent_velocity_publications() {
    run(false);
    run(true);
}
