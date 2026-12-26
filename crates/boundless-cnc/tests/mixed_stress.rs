//! Deterministic mixed streaming stress through the public controller and HAL.

use boundless_benchmark::measurement::allocations::{AllocationTracker, CountingAllocator};
use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, DriveFault, Execution, Feedback, Limits,
    MotionConfig, ProcessInputs, SchedulingError, SchedulingStatus, Setpoint,
};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, MotionOperation,
    OperationStream, TraversalConfig, TraversalItem, TraversalPath, TraversalSequence,
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, AtomicUsize, Ordering},
    },
    thread::{self, ThreadId},
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const ROUNDS: usize = 512;
const OPERATIONS: usize = ROUNDS * 4;
const MIN_CYCLES: u64 = 1_000_000;
const EPS: f64 = 1e-8;

#[derive(Default)]
struct Observations {
    produced: AtomicUsize,
    cycles: AtomicU64,
    peaks: AtomicUsize,
    allocations: AtomicU64,
    reallocations: AtomicU64,
    deallocations: AtomicU64,
    producer_drop: Mutex<Option<ThreadId>>,
    worker: Mutex<Option<ThreadId>>,
}

// Advance logical time without waiting for the configured physical period.
struct LogicalScheduler(u64);

impl CycleScheduler for LogicalScheduler {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "logical",
            fallback: None,
        })
    }

    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        self.0 += 1;
        if self.0.is_multiple_of(4) {
            // Give the bounded producer time to replenish the queue.
            thread::sleep(Duration::from_micros(150));
        }
        Ok(())
    }
}

struct Program {
    next: usize,
    axes: AxisSpace,
    limits: AxisKinematicLimits,
    observations: Arc<Observations>,
}

impl Iterator for Program {
    type Item = MotionOperation;

    fn next(&mut self) -> Option<Self::Item> {
        if self.next == OPERATIONS {
            return None;
        }
        let index = self.next;
        self.next += 1;
        self.observations.produced.fetch_add(1, Ordering::Release);
        let line = |from, to| {
            TraversalPath::Line(
                LinearPath::new(
                    self.axes.position([from]).unwrap(),
                    self.axes.position([to]).unwrap(),
                )
                .unwrap(),
            )
        };
        Some(match index % 4 {
            0 => MotionOperation::Planned("G90 G01 X10 F120".into()),
            1 => MotionOperation::Reactive {
                path: line(10., 20.),
                limits: self.limits.clone(),
                channel: 0,
                max_advance_velocity: 2.,
                max_retract_velocity: 2.,
            },
            2 => MotionOperation::Traversal {
                sequence: TraversalSequence {
                    items: vec![TraversalItem {
                        path: line(20., 30.),
                        config: TraversalConfig {
                            periodic: None,
                            channel: 0,
                            max_duration: Duration::from_secs(30),
                            max_advance_velocity: 2.,
                            max_retract_velocity: 2.,
                            return_velocity: 2.,
                        },
                    }],
                },
                limits: self.limits.clone(),
            },
            _ => MotionOperation::Planned("G90 G01 X0 F120".into()),
        })
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let remaining = OPERATIONS - self.next;
        (remaining, Some(remaining))
    }
}

impl ExactSizeIterator for Program {}

impl Drop for Program {
    fn drop(&mut self) {
        *self.observations.producer_drop.lock().unwrap() = Some(thread::current().id());
    }
}

struct MeasuredBus {
    inner: VirtualBus,
    observations: Arc<Observations>,
    tracker: Option<AllocationTracker>,
    at_peak: bool,
}

impl Bus for MeasuredBus {
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, cycle, feedback)
    }

    fn layout(&self) -> boundless_sdk::hal::ProcessLayout {
        self.inner.layout()
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        // Start on the cyclic thread; include transitions and queue handoffs.
        self.tracker.get_or_insert_with(AllocationTracker::start);
        let position = commands[0].position;
        if (position - 30.).abs() < EPS && !self.at_peak {
            self.observations.peaks.fetch_add(1, Ordering::Relaxed);
            self.at_peak = true;
        } else if position < 25. {
            self.at_peak = false;
        }
        self.observations.cycles.fetch_add(1, Ordering::Relaxed);
        self.inner.exchange(commands, outputs, feedback, inputs)
    }

    fn shutdown(&mut self) {
        self.inner.shutdown();
        if let Some(tracker) = self.tracker.take() {
            let counts = tracker.snapshot().counters;
            drop(tracker);
            self.observations
                .allocations
                .store(counts.allocation_count, Ordering::Relaxed);
            self.observations
                .reallocations
                .store(counts.reallocation_count, Ordering::Relaxed);
            self.observations
                .deallocations
                .store(counts.deallocation_count, Ordering::Relaxed);
        }
        *self.observations.worker.lock().unwrap() = Some(thread::current().id());
    }
}

struct Shutdown(Controller);

impl Drop for Shutdown {
    fn drop(&mut self) {
        let _ = self.0.try_shutdown();
    }
}

#[test]
#[ignore = "run in release: cargo test --release -p boundless-cnc --test mixed_stress -- --ignored"]
fn million_cycle_mixed_stream() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let limit = AxisKinematicLimit::new(Some(5.), Some(50.), Some(50.), Some(500.)).unwrap();
    let limits = AxisKinematicLimits::new(axes.clone(), [limit]).unwrap();
    let observations = Arc::new(Observations::default());
    let program = Program {
        next: 0,
        axes,
        limits,
        observations: Arc::clone(&observations),
    };
    let motion = MotionConfig::stream(OperationStream::new(program, 1), |slots| {
        slots.indices().eq([0])
    })
    .queue_capacity(1);
    let bus = MeasuredBus {
        inner: VirtualBus::default()
            .with_layout(boundless_sdk::hal::ProcessLayout {
                inputs: boundless_sdk::hal::Channels {
                    numeric: 1,
                    ..Default::default()
                },
                ..Default::default()
            })
            .with_device(|_, inputs| inputs.set_numeric(0, boundless_sdk::hal::Sample::Value(1.))),
        observations: Arc::clone(&observations),
        tracker: None,
        at_peak: false,
    };
    let cnc = Shutdown(
        Controller::builder(
            Configuration {
                id: "mixed-stream-stress".into(),
                axes: vec![Axis {
                    id: "X".into(),
                    initial: 0.,
                }],
                limits: Limits {
                    velocity: 20.,
                    acceleration: 200.,
                    jerk: 2000.,
                    cycle: Duration::from_millis(10),
                },
            },
            bus,
            motion,
        )
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(LogicalScheduler(0))
        .build()
        .unwrap(),
    );
    // A capacity of one must not eagerly consume the entire iterator.
    thread::sleep(Duration::from_millis(20));
    let preloaded = observations.produced.load(Ordering::Acquire);
    assert!(
        preloaded > 0 && preloaded <= 16,
        "preloaded {preloaded} operations"
    );
    cnc.0.start().unwrap();
    let deadline = Instant::now() + Duration::from_secs(600);
    loop {
        if let Some(status) = cnc.0.operation_status() {
            assert_eq!(status.total, OPERATIONS);
            assert_ne!(status.overall, Execution::Faulted, "{status:?}");
            if status.overall == Execution::Completed {
                break;
            }
        }
        assert!(Instant::now() < deadline, "mixed stream timed out");
        thread::sleep(Duration::from_millis(5));
    }
    cnc.0.try_shutdown().unwrap();
    let cycles = observations.cycles.load(Ordering::Relaxed);
    assert!(cycles >= MIN_CYCLES, "only {cycles} cycles");
    assert_eq!(observations.produced.load(Ordering::Acquire), OPERATIONS);
    assert_eq!(observations.peaks.load(Ordering::Relaxed), ROUNDS);
    assert_eq!(observations.allocations.load(Ordering::Relaxed), 0);
    assert_eq!(observations.reallocations.load(Ordering::Relaxed), 0);
    assert_eq!(observations.deallocations.load(Ordering::Relaxed), 0);
    let producer = *observations.producer_drop.lock().unwrap();
    let worker = *observations.worker.lock().unwrap();
    assert!(producer.is_some() && worker.is_some());
    assert_ne!(producer, worker, "iterator destroyed on cyclic worker");
}
