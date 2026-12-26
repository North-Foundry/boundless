//! Public API regressions for bounded mixed operation streaming.

use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, DriveFault, Execution, Feedback, Limits,
    MotionConfig, ProcessInputs, SchedulingError, SchedulingStatus, Setpoint,
};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, MotionOperation, OperationKind,
    OperationStream, TraversalConfig, TraversalItem, TraversalPath, TraversalSequence,
    hal::{Channels, ProcessLayout, ProcessOutputs, Sample},
};
use boundless_sim::VirtualBus;
use crossbeam_channel::{Receiver, Sender, bounded};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

/// Pace exchanges so the producer and controller actor can run between ticks.
struct Scheduler {
    slow: bool,
}

impl Scheduler {
    /// Select interactive pacing or faster pacing for stress runs.
    fn new(slow: bool) -> Self {
        Self { slow }
    }
}

impl CycleScheduler for Scheduler {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test",
            fallback: None,
        })
    }

    /// Delay each exchange to allow the producer to replenish samples.
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        if self.slow {
            thread::sleep(Duration::from_micros(100));
        } else {
            // Give the producer time to refill its bounded sample channel.
            thread::sleep(Duration::from_micros(50));
        }
        Ok(())
    }
}

#[derive(Default)]
/// Shared observations and input controls for the simulated bus.
struct Signals {
    demand: AtomicU64,
    invalid: AtomicBool,
    capture: AtomicUsize,
    ticks: AtomicU64,
    position: AtomicU64,
    velocity: AtomicU64,
    jump: AtomicBool,
    blended: AtomicBool,
}

type Record = (u64, Setpoint, f64);

/// Virtual bus with bounded capture and continuity checks.
struct RecordingBus {
    inner: VirtualBus,
    signals: Arc<Signals>,
    send: Sender<Record>,
    previous: Option<f64>,
}

impl Bus for RecordingBus {
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, cycle, feedback)
    }

    fn layout(&self) -> ProcessLayout {
        ProcessLayout {
            inputs: Channels {
                numeric: 1,
                ..Default::default()
            },
            ..Default::default()
        }
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        let command = commands[0];
        let tick = self.signals.ticks.fetch_add(1, Ordering::AcqRel);
        // The machine has a 20 mm/s limit and a 10 ms logical cycle.
        if self
            .previous
            .is_some_and(|p| (command.position - p).abs() > 0.2 + 1e-8)
        {
            self.signals.jump.store(true, Ordering::Release);
        }
        self.previous = Some(command.position);
        self.signals
            .position
            .store(command.position.to_bits(), Ordering::Release);
        self.signals
            .velocity
            .store(command.velocity.to_bits(), Ordering::Release);
        if (command.position - 2.5).abs() < 0.03 && command.velocity > 0.01 {
            self.signals.blended.store(true, Ordering::Release);
        }
        let demand = f64::from_bits(self.signals.demand.load(Ordering::Acquire));
        if demand == 1.
            && self
                .signals
                .capture
                .try_update(Ordering::AcqRel, Ordering::Acquire, |n| n.checked_sub(1))
                .is_ok()
        {
            let _ = self.send.try_send((tick, command, demand));
        }
        let sample = if self.signals.invalid.load(Ordering::Acquire) {
            Sample::Missing
        } else {
            Sample::Value(demand)
        };
        inputs.set_numeric(0, sample)
    }

    fn shutdown(&mut self) {
        self.inner.shutdown();
    }
}

/// Construct the single-axis machine used by these tests.
fn machine() -> Configuration {
    Configuration {
        id: "stream-test".into(),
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
    }
}

/// Describe a mixed program with relative moves on both sides of a handoff.
fn operations() -> Vec<MotionOperation> {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let limits = AxisKinematicLimits::new(
        axes.clone(),
        [AxisKinematicLimit::new(Some(5.), Some(50.), Some(50.), Some(500.)).unwrap()],
    )
    .unwrap();
    let line = |a, b| {
        TraversalPath::Line(
            LinearPath::new(axes.position([a]).unwrap(), axes.position([b]).unwrap()).unwrap(),
        )
    };
    vec![
        MotionOperation::Planned("G91 G01 X1 F120".into()),
        MotionOperation::Reactive {
            path: line(1., 2.),
            limits: limits.clone(),
            channel: 0,
            max_advance_velocity: 2.,
            max_retract_velocity: 2.,
        },
        MotionOperation::Traversal {
            sequence: TraversalSequence {
                items: vec![TraversalItem {
                    path: line(2., 3.),
                    config: TraversalConfig {
                        periodic: None,
                        channel: 0,
                        max_duration: Duration::from_secs(2),
                        max_advance_velocity: 2.,
                        max_retract_velocity: 2.,
                        return_velocity: 2.,
                    },
                }],
            },
            limits,
        },
        // Adjacent planned chunks share modal distance and feed settings.
        MotionOperation::Planned("G01 X0.5".into()),
        MotionOperation::Planned("G01 X0.5".into()),
    ]
}

/// Start a controller with a one-entry streaming queue.
fn fixture(ops: Vec<MotionOperation>, slow: bool) -> (Controller, Arc<Signals>, Receiver<Record>) {
    let signals = Arc::new(Signals::default());
    let (send, receive) = bounded(64);
    let bus = RecordingBus {
        inner: VirtualBus::default().with_layout(ProcessLayout {
            inputs: Channels {
                numeric: 1,
                ..Default::default()
            },
            ..Default::default()
        }),
        signals: signals.clone(),
        send,
        previous: None,
    };
    let motion = MotionConfig::stream(OperationStream::new(ops.into_iter(), 1), |slots| {
        slots.indices().eq([0])
    })
    .queue_capacity(1);
    let cnc = Controller::builder(machine(), bus, motion)
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(Scheduler::new(slow))
        .build()
        .unwrap();
    (cnc, signals, receive)
}

/// Wait for an observable condition with a bounded wall clock deadline.
fn wait_until(mut predicate: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(60);
    while !predicate() {
        assert!(Instant::now() < deadline, "stream timed out");
        thread::sleep(Duration::from_millis(1));
    }
}

/// Wait until the reactive source owns the axis.
fn wait_reactive(cnc: &Controller) {
    wait_until(|| {
        cnc.operation_status().is_some_and(|s| {
            assert_ne!(s.overall, Execution::Faulted, "{s:?}");
            s.kind == OperationKind::Reactive && s.overall == Execution::Running
        })
    });
}

#[test]
/// Check modal continuity, next-cycle feedback and hold with a full queue.
fn mixed_stream_modal_feedback_and_hold() {
    let (cnc, signals, receive) = fixture(operations(), true);
    cnc.start().unwrap();
    wait_reactive(&cnc);
    // Keep the producer under pressure while the active source has zero demand.
    let before = signals.ticks.load(Ordering::Acquire);
    wait_until(|| signals.ticks.load(Ordering::Acquire) >= before + 50);
    cnc.pause().unwrap();
    assert_eq!(cnc.operation_status().unwrap().overall, Execution::Paused);
    let held = f64::from_bits(signals.position.load(Ordering::Acquire));
    let before = signals.ticks.load(Ordering::Acquire);
    wait_until(|| signals.ticks.load(Ordering::Acquire) >= before + 20);
    assert_eq!(
        held,
        f64::from_bits(signals.position.load(Ordering::Acquire))
    );
    cnc.resume().unwrap();

    // Capture the exchange that changes demand and its immediate successor.
    signals.capture.store(3, Ordering::Release);
    signals.demand.store(1.0_f64.to_bits(), Ordering::Release);
    let records: Vec<_> = (0..3)
        .map(|_| receive.recv_timeout(Duration::from_secs(5)).unwrap())
        .collect();
    for pair in records.windows(2) {
        assert_eq!(pair[1].0, pair[0].0 + 1);
    }
    let change = records
        .windows(2)
        .find(|p| p[0].2 == 1. && p[0].1.velocity == 0.)
        .expect("capture demand at rest");
    assert!(
        change[1].1.velocity > 0.,
        "input must affect the next command"
    );
    wait_until(|| {
        cnc.operation_status().is_some_and(|s| {
            assert_ne!(s.overall, Execution::Faulted, "{s:?}");
            s.overall == Execution::Completed
        })
    });
    assert!((f64::from_bits(signals.position.load(Ordering::Acquire)) - 3.).abs() < 1e-8);
    assert!(
        signals.blended.load(Ordering::Acquire),
        "planned chunks must retain lookahead"
    );
    assert!(!signals.jump.load(Ordering::Acquire));
    cnc.try_shutdown().unwrap();
}

#[test]
/// Verify that stop and invalid input prevent later operations from starting.
fn stop_and_fault_do_not_advance_the_stream() {
    for fault in [false, true] {
        let (cnc, signals, _) = fixture(operations(), true);
        cnc.start().unwrap();
        wait_reactive(&cnc);
        if fault {
            signals.invalid.store(true, Ordering::Release);
            wait_until(|| {
                cnc.operation_status()
                    .is_some_and(|s| s.overall == Execution::Faulted)
            });
        } else {
            cnc.stop().unwrap();
            wait_until(|| {
                cnc.operation_status()
                    .is_some_and(|s| s.overall == Execution::Stopped)
            });
        }
        assert_eq!(
            cnc.operation_status().unwrap().kind,
            OperationKind::Reactive
        );
        assert!(!signals.jump.load(Ordering::Acquire));
        if fault {
            let _ = cnc.try_shutdown();
        } else {
            cnc.try_shutdown().unwrap();
        }
    }
}

#[test]
#[ignore = "long logical cycle stress"]
/// Exercise a long planned span and adjacent chunks over millions of logical cycles.
fn million_cycle_planned_stream() {
    // At 0.01 mm/min, 1.8 millimeters takes 1,080,000 logical cycles.
    let mut ops = vec![MotionOperation::Planned("G91 G01 X1 F0.01".into())];
    ops.extend((0..40).map(|_| MotionOperation::Planned("G01 X0.02".into())));
    let (cnc, signals, _) = fixture(ops, false);
    cnc.start().unwrap();
    let deadline = Instant::now() + Duration::from_secs(600);
    loop {
        if let Some(s) = cnc.operation_status() {
            assert_ne!(s.overall, Execution::Faulted, "{s:?}");
            if s.overall == Execution::Completed {
                break;
            }
        }
        assert!(Instant::now() < deadline, "stress timed out");
        thread::sleep(Duration::from_millis(10));
    }
    assert!(signals.ticks.load(Ordering::Acquire) >= 1_000_000);
    assert!(!signals.jump.load(Ordering::Acquire));
    assert!((f64::from_bits(signals.position.load(Ordering::Acquire)) - 1.8).abs() < 1e-8);
    cnc.try_shutdown().unwrap();
}

#[test]
/// Verify that a held source bounds consumption of a large lazy program.
fn lazy_source_does_not_run_ahead_of_held_motion() {
    let pulled = Arc::new(AtomicUsize::new(0));
    let count = pulled.clone();
    let mut first = operations().into_iter();
    let source = (0..100_000).map(move |i| {
        count.fetch_add(1, Ordering::AcqRel);
        if i < 5 {
            first.next().unwrap()
        } else {
            MotionOperation::Planned("G01 X0.1".into())
        }
    });
    let signals = Arc::new(Signals::default());
    let (send, _) = bounded(1);
    let bus = RecordingBus {
        inner: VirtualBus::default().with_layout(ProcessLayout {
            inputs: Channels {
                numeric: 1,
                ..Default::default()
            },
            ..Default::default()
        }),
        signals: signals.clone(),
        send,
        previous: None,
    };
    let motion = MotionConfig::stream(OperationStream::new(source, 1), |_| true).queue_capacity(1);
    let cnc = Controller::builder(machine(), bus, motion)
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(Scheduler::new(true))
        .build()
        .unwrap();
    cnc.start().unwrap();
    wait_reactive(&cnc);
    let tick = signals.ticks.load(Ordering::Acquire);
    wait_until(|| signals.ticks.load(Ordering::Acquire) >= tick + 100);
    assert!(pulled.load(Ordering::Acquire) < 1000);
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
}
