//! Run a finite mixed program on one virtual machine using the public API.

use boundless_benchmark::measurement::allocations::{AllocationTracker, CountingAllocator};
use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, DriveFault, Execution, Feedback, Limits,
    MotionConfig, ProcessInputs, SchedulingError, SchedulingStatus, Setpoint,
};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, MotionOperation, OperationKind,
    TraversalConfig, TraversalItem, TraversalOutcome, TraversalPath, TraversalSequence,
};
use boundless_sim::VirtualBus;
use crossbeam_channel::{Sender, bounded};
use std::{
    sync::{
        Arc,
        atomic::{AtomicU64, AtomicUsize, Ordering},
    },
    thread::{self, ThreadId},
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const EPS: f64 = 1e-8;

/**
 * Advance logical cycles while allowing the controller actor to run.
 */
struct Scheduler;

impl CycleScheduler for Scheduler {
    /**
     * Accept the configured logical period.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test",
            fallback: None,
        })
    }

    /**
     * Yield briefly between exchanges.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        thread::sleep(Duration::from_micros(100));
        Ok(())
    }
}

/**
 * Record one exchanged command and the process demand supplied for the next tick.
 */
struct Sample {
    command: [Setpoint; 2],
    demand: f64,
    worker: ThreadId,
}

/**
 * Count bus lifecycle calls across the entire program.
 */
#[derive(Default)]
struct Lifecycle {
    initialized: AtomicUsize,
    shutdown: AtomicUsize,
    overflow: AtomicUsize,
    allocations: AtomicU64,
    reallocations: AtomicU64,
    deallocations: AtomicU64,
    tracked: AtomicUsize,
}

/**
 * A virtual bus with a deterministic process signal and nonblocking trace.
 */
struct ScriptedBus {
    inner: VirtualBus,
    trace: Sender<Sample>,
    lifecycle: Arc<Lifecycle>,
    reactive_phase: u8,
    stalled_ticks: usize,
    retried: bool,
    tracker: Option<AllocationTracker>,
}

impl Bus for ScriptedBus {
    /**
     * Initialize the drives once.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.lifecycle.initialized.fetch_add(1, Ordering::Relaxed);
        self.inner.initialize(axes, cycle, feedback)
    }

    /**
     * Exchange commands with the virtual drives.
     */
    fn layout(&self) -> boundless_sdk::hal::ProcessLayout {
        boundless_sdk::hal::ProcessLayout {
            inputs: boundless_sdk::hal::Channels {
                numeric: 4,
                ..Default::default()
            },
            ..Default::default()
        }
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        // Initialize thread identity before counting the first cyclic exchange.
        let worker = thread::current().id();
        if self.tracker.is_none() {
            self.tracker = Some(AllocationTracker::start());
        }
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        let command: [Setpoint; 2] = commands.try_into().unwrap();
        let x = command[0];
        let demand = if x.position < 1. - EPS {
            -1.
        } else if x.position < 2. - EPS {
            if self.reactive_phase == 0 && x.position > 1.45 {
                self.reactive_phase = 1;
            }
            if self.reactive_phase == 1 && x.velocity.abs() < EPS {
                self.reactive_phase = 2;
            }
            if self.reactive_phase == 2 && x.position < 1.2 {
                self.reactive_phase = 3;
            }
            match self.reactive_phase {
                1 => 0.,
                2 => -1.,
                _ => 1.,
            }
        } else {
            if !self.retried && x.position > 2.05 && self.stalled_ticks == 0 {
                self.stalled_ticks = 1;
            }
            if self.stalled_ticks > 0 && !self.retried {
                self.stalled_ticks += 1;
                if self.stalled_ticks > 230
                    && (x.position - 2.).abs() < EPS
                    && x.velocity.abs() < EPS
                {
                    self.retried = true;
                }
            }
            if self.stalled_ticks > 0 && !self.retried {
                0.
            } else {
                1.
            }
        };
        if self
            .trace
            .try_send(Sample {
                command,
                demand,
                worker,
            })
            .is_err()
        {
            self.lifecycle.overflow.fetch_add(1, Ordering::Relaxed);
        }
        inputs.set_numeric(0, boundless_sdk::hal::Sample::Value(demand))?;
        Ok(())
    }

    /**
     * Disable the drives after the controller shuts down.
     */
    fn shutdown(&mut self) {
        self.lifecycle.shutdown.fetch_add(1, Ordering::Relaxed);
        self.inner.shutdown();
        if let Some(tracker) = self.tracker.take() {
            let counts = tracker.snapshot().counters;
            drop(tracker);
            self.lifecycle
                .allocations
                .store(counts.allocation_count, Ordering::Relaxed);
            self.lifecycle
                .reallocations
                .store(counts.reallocation_count, Ordering::Relaxed);
            self.lifecycle
                .deallocations
                .store(counts.deallocation_count, Ordering::Relaxed);
            self.lifecycle.tracked.store(1, Ordering::Release);
        }
    }
}

/**
 * Construct an independent Cartesian machine.
 */
fn machine() -> Configuration {
    Configuration {
        id: "mixed".into(),
        axes: ["X", "Y"]
            .into_iter()
            .map(|id| Axis {
                id: id.into(),
                initial: 0.,
            })
            .collect(),
        limits: Limits {
            velocity: 20.,
            acceleration: 200.,
            jerk: 2000.,
            cycle: Duration::from_millis(10),
        },
    }
}

/**
 * Make an absolute SDK line.
 */
fn line(axes: &AxisSpace, start: [f64; 2], end: [f64; 2]) -> TraversalPath {
    TraversalPath::Line(
        LinearPath::new(axes.position(start).unwrap(), axes.position(end).unwrap()).unwrap(),
    )
}

/**
 * Check a stationary reference at a specified point.
 */
fn at(command: [Setpoint; 2], point: [f64; 2]) -> bool {
    command
        .iter()
        .zip(point)
        .all(|(axis, position)| (axis.position - position).abs() < EPS && axis.velocity.abs() < EPS)
}

/**
 * Run planned, reactive, traversal and planned operations on the same controller.
 */
#[test]
fn mixed_program_preserves_references_and_retries() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let limit = AxisKinematicLimit::new(Some(5.), Some(50.), Some(50.), Some(500.)).unwrap();
    let limits = AxisKinematicLimits::new(axes.clone(), [limit; 2]).unwrap();
    let config = TraversalConfig {
        periodic: None,
        channel: 0,
        max_duration: Duration::from_secs(2),
        max_advance_velocity: 2.,
        max_retract_velocity: 2.,
        return_velocity: 2.,
    };
    let sequence = TraversalSequence {
        items: [[3., 0.], [2., 1.]]
            .into_iter()
            .map(|end| TraversalItem {
                path: line(&axes, [2., 0.], end),
                config,
            })
            .collect(),
    };
    let operations = vec![
        MotionOperation::Planned("G90 G01 X1 Y0 F120".into()),
        MotionOperation::Reactive {
            path: line(&axes, [1., 0.], [2., 0.]),
            limits: limits.clone(),
            channel: 0,
            max_advance_velocity: 2.,
            max_retract_velocity: 2.,
        },
        MotionOperation::Traversal { sequence, limits },
        MotionOperation::Planned("G90 G01 X3 Y2 F120".into()),
    ];
    let (send, receive) = bounded(65_536);
    let lifecycle = Arc::new(Lifecycle::default());
    let bus = ScriptedBus {
        inner: VirtualBus::default().with_layout(boundless_sdk::hal::ProcessLayout {
            inputs: boundless_sdk::hal::Channels {
                numeric: 4,
                ..Default::default()
            },
            ..Default::default()
        }),
        trace: send,
        lifecycle: Arc::clone(&lifecycle),
        reactive_phase: 0,
        stalled_ticks: 0,
        retried: false,
        tracker: None,
    };
    let motion = MotionConfig::operations(operations, |slots| slots.indices().eq([0, 1]));
    let cnc = Controller::builder(machine(), bus, motion)
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(Scheduler)
        .build()
        .unwrap();
    cnc.start().unwrap();
    let deadline = Instant::now() + Duration::from_secs(15);
    let mut seen = [false; 4];
    loop {
        if let Some(status) = cnc.operation_status() {
            assert_eq!(status.total, 4);
            assert!(status.index < 4);
            assert_eq!(
                status.kind,
                [
                    OperationKind::Planned,
                    OperationKind::Reactive,
                    OperationKind::Traversal,
                    OperationKind::Planned
                ][status.index]
            );
            assert_ne!(status.overall, Execution::Faulted, "{status:?}");
            seen[status.index] = true;
            if status.overall == Execution::Completed {
                break;
            }
        }
        assert!(Instant::now() < deadline, "mixed execution timed out");
        thread::sleep(Duration::from_millis(1));
    }
    assert!(seen.into_iter().all(|value| value));
    let traversal = cnc.traversal_status().unwrap();
    assert_eq!(traversal.completed, 2);
    assert_eq!(traversal.active, None);
    assert_eq!(traversal.last_outcome, Some(TraversalOutcome::ReachedEnd));
    assert_eq!(traversal.items[0].attempts, 2);
    assert_eq!(traversal.items[1].attempts, 1);
    assert!(traversal.items.iter().all(|item| item.completed));
    cnc.try_shutdown().unwrap();
    assert_eq!(lifecycle.initialized.load(Ordering::Relaxed), 1);
    assert_eq!(lifecycle.shutdown.load(Ordering::Relaxed), 1);
    assert_eq!(lifecycle.overflow.load(Ordering::Relaxed), 0);
    assert_eq!(lifecycle.tracked.load(Ordering::Acquire), 1);
    assert_eq!(lifecycle.allocations.load(Ordering::Relaxed), 0);
    assert_eq!(lifecycle.reallocations.load(Ordering::Relaxed), 0);
    assert_eq!(lifecycle.deallocations.load(Ordering::Relaxed), 0);
    let trace: Vec<_> = receive.try_iter().collect();
    assert!(!trace.is_empty());
    assert!(trace.iter().all(|sample| sample.worker == trace[0].worker));
    assert!(trace.iter().any(|sample| at(sample.command, [1., 0.])));
    assert!(trace.iter().any(|sample| at(sample.command, [2., 0.])));
    assert!(trace.iter().any(|sample| at(sample.command, [3., 0.])));
    assert!(trace.iter().any(|sample| at(sample.command, [2., 1.])));
    assert!(trace.iter().any(|sample| at(sample.command, [3., 2.])));
    assert!(
        trace
            .iter()
            .any(|sample| sample.demand == 0. && sample.command[0].velocity.abs() < EPS)
    );
    assert!(trace.iter().any(|sample| sample.command[0].position > 1.
        && sample.command[0].position < 2.
        && sample.command[0].velocity < -EPS));
    for pair in trace.windows(2) {
        for axis in 0..2 {
            assert!(
                (pair[1].command[axis].position - pair[0].command[axis].position).abs()
                    <= 20. * 0.01 + EPS,
                "position discontinuity"
            );
        }
    }
    let final_start = trace
        .iter()
        .rposition(|sample| at(sample.command, [2., 0.]))
        .unwrap();
    for sample in &trace[..=final_start] {
        let [x, y] = sample.command.map(|axis| axis.position);
        assert!(
            y.abs() < EPS || ((x - 2.).abs() < EPS && (-EPS..=1. + EPS).contains(&y)),
            "off the programmed geometry: {x}, {y}"
        );
        assert!((-EPS..=3. + EPS).contains(&x));
    }
    let start = trace[final_start].command;
    assert!(at(start, [2., 0.]));
    for sample in &trace[final_start..] {
        let [x, y] = sample.command.map(|axis| axis.position);
        assert!(((x - 2.) * 2. - y).abs() < EPS, "off final planned line");
    }
}
