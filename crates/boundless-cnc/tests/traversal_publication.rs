//! Exercise public status handoff under continuous one-tick retries.

use boundless_benchmark::measurement::allocations::{AllocationTracker, CountingAllocator};
use boundless_cnc::{
    Axis, Configuration, Controller, CycleScheduler, Limits, MotionConfig, SchedulingError,
    SchedulingStatus,
};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, TraversalConfig, TraversalItem,
    TraversalOutcome, TraversalPath, TraversalSequence, TraversalSequenceStatus,
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct Unpaced;

impl CycleScheduler for Unpaced {
    /**
     * Run on the ordinary test thread policy.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test",
            fallback: None,
        })
    }

    /**
     * Advance logical time without sleeping. Reports may overtake the actor.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        Ok(())
    }
}

/**
 * Every accepted attempt spends one tick at rest before it times out.
 * Counts must identify a single prefix of the declared round-robin order.
 */
fn verify(status: &TraversalSequenceStatus) -> u64 {
    let attempts = status.items.iter().map(|item| item.attempts).sum::<u64>();
    assert!(attempts > 0);
    let count = status.items.len() as u64;
    assert_eq!(status.active, Some(((attempts - 1) % count) as usize));
    assert_eq!(status.completed, 0);
    for (index, item) in status.items.iter().enumerate() {
        assert!(!item.completed);
        assert_eq!(
            item.attempts,
            attempts / count + u64::from((index as u64) < attempts % count)
        );
    }
    attempts
}

/**
 * Sample the cyclic thread only, including handoffs and reporting. Reads
 * on the caller may allocate and must never mutate the worker's records.
 */
#[test]
fn observed_retries_are_coherent_and_heap_free() {
    let period = Duration::from_millis(1);
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let line = LinearPath::new(axes.position([0.]).unwrap(), axes.position([1.]).unwrap()).unwrap();
    let limit = AxisKinematicLimit::new(Some(1.), Some(10.), Some(10.), Some(100.)).unwrap();
    let limits = AxisKinematicLimits::new(axes, [limit]).unwrap();
    let item = TraversalItem {
        path: TraversalPath::Line(line),
        config: TraversalConfig {
            periodic: None,
            channel: 0,
            max_duration: period,
            max_advance_velocity: 1.,
            max_retract_velocity: 1.,
            return_velocity: 1.,
        },
    };
    let sequence = TraversalSequence {
        items: vec![item; 37],
    };
    let machine = Configuration {
        id: "observed".into(),
        axes: vec![Axis {
            id: "X".into(),
            initial: 0.,
        }],
        limits: Limits {
            velocity: 1.,
            acceleration: 10.,
            jerk: 100.,
            cycle: period,
        },
    };
    let bus = VirtualBus::default()
        .with_layout(boundless_sdk::hal::ProcessLayout {
            inputs: boundless_sdk::hal::Channels {
                numeric: 1,
                ..Default::default()
            },
            ..Default::default()
        })
        .with_device(|_, inputs| inputs.set_numeric(0, boundless_sdk::hal::Sample::Value(0.)));
    let enabled = Arc::new(AtomicBool::new(false));
    let active = enabled.clone();
    let window = if cfg!(debug_assertions) {
        10_000
    } else {
        1_000_000
    };
    let mut ticks = 0;
    let mut tracker = None;
    let (send, receive) = crossbeam_channel::bounded(1);
    let cnc = Controller::builder(
        machine,
        bus,
        MotionConfig::traversals(sequence, limits, |_| true),
    )
    .scheduler(Unpaced)
    .cycle_timing(move |_| {
        if !active.load(Ordering::Acquire) || ticks > window {
            return;
        }
        if ticks == 0 {
            tracker = Some(AllocationTracker::start());
        }
        if ticks == window {
            let tracking = tracker.take().unwrap();
            let counts = tracking.snapshot().counters;
            drop(tracking);
            send.try_send(counts).unwrap();
        }
        ticks += 1;
    })
    .build()
    .unwrap();
    assert_eq!(cnc.traversal_status().unwrap().active, None);
    cnc.start().unwrap();
    enabled.store(true, Ordering::Release);
    let deadline = Instant::now() + Duration::from_secs(30);
    let mut previous = 0;
    let counts = loop {
        let attempts = verify(&cnc.traversal_status().unwrap());
        assert!(attempts >= previous);
        previous = attempts;
        if let Ok(counts) = receive.try_recv() {
            break counts;
        }
        assert!(Instant::now() < deadline);
        std::thread::yield_now();
    };
    cnc.stop().unwrap();
    let stopped = cnc.traversal_status().unwrap();
    assert!(verify(&stopped) >= window);
    assert_eq!(stopped.last_outcome, Some(TraversalOutcome::TimedOut));
    cnc.try_shutdown().unwrap();
    assert_eq!(cnc.traversal_status().unwrap(), stopped);
    assert_eq!(counts.allocation_count, 0);
    assert_eq!(counts.reallocation_count, 0);
    assert_eq!(counts.deallocation_count, 0);
}
