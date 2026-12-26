//! Public lifecycle and admission tests for sequential CNC operations.

use boundless_cnc::{
    Axis, AxisOwnership, Bus, Configuration, Controller, CycleScheduler, DriveFault, DriveState,
    Error, Execution, Feedback, Limits, MotionConfig, ProcessInputs, SchedulingError,
    SchedulingStatus, Setpoint, ShutdownError,
};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, MotionOperation, OperationKind,
    TraversalConfig, TraversalItem, TraversalPath, TraversalSequence,
};
use std::{
    sync::{
        Arc,
        atomic::{AtomicU8, AtomicU64, AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const TIMEOUT: Duration = Duration::from_secs(10);
const CYCLE: Duration = Duration::from_millis(10);

struct Scheduler;

impl CycleScheduler for Scheduler {
    /**
     * Use a portable test policy.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "operation_test",
            fallback: None,
        })
    }

    /**
     * Pace the logical clock so the caller can interrupt a moving operation.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        thread::sleep(Duration::from_millis(1));
        Ok(())
    }
}

#[derive(Default)]
struct Observations {
    exchanges: AtomicUsize,
    position: AtomicU64,
    velocity: AtomicU64,
    demand: AtomicU8,
    initializations: AtomicUsize,
    shutdowns: AtomicUsize,
}

struct TestBus(Arc<Observations>);

impl Bus for TestBus {
    /**
     * Initialize stationary drives once.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        _: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.0.initializations.fetch_add(1, Ordering::Release);
        for (drive, axis) in feedback.iter_mut().zip(axes) {
            drive.position = axis.initial;
            drive.velocity = 0.;
            drive.state = DriveState::Enabled;
        }
        Ok(())
    }

    /**
     * Follow the exchanged references and record the first drive.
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
        _outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        for (drive, command) in feedback.iter_mut().zip(commands) {
            drive.position = command.position;
            drive.velocity = command.velocity;
            drive.state = DriveState::Enabled;
        }
        self.0
            .position
            .store(commands[0].position.to_bits(), Ordering::Release);
        self.0
            .velocity
            .store(commands[0].velocity.to_bits(), Ordering::Release);
        self.0.exchanges.fetch_add(1, Ordering::Release);
        let mode = self.0.demand.load(Ordering::Acquire);
        let value = match mode {
            1 => Some(0.),
            2 => None,
            3 => Some(f64::NAN),
            4 => None,
            5 => Some(1.01),
            _ => Some(1.),
        };
        inputs.set_numeric(
            0,
            if mode == 4 {
                boundless_sdk::hal::Sample::Stale
            } else {
                value.map_or(
                    boundless_sdk::hal::Sample::Missing,
                    boundless_sdk::hal::Sample::Value,
                )
            },
        )?;
        Ok(())
    }

    /**
     * Record bus shutdown.
     */
    fn shutdown(&mut self) {
        self.0.shutdowns.fetch_add(1, Ordering::Release);
    }
}

/**
 * Configure two independent linear drives.
 */
fn machine() -> Configuration {
    Configuration {
        id: "operations".into(),
        axes: ["X", "Y"]
            .map(|id| Axis {
                id: id.into(),
                initial: 0.,
            })
            .into(),
        limits: Limits {
            velocity: 10.,
            acceleration: 100.,
            jerk: 1000.,
            cycle: CYCLE,
        },
    }
}

/**
 * Construct a single-axis path and its matching physical limits.
 */
fn geometry(start: f64, end: f64) -> (TraversalPath, AxisKinematicLimits) {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let path = LinearPath::new(
        space.position([start]).unwrap(),
        space.position([end]).unwrap(),
    )
    .unwrap();
    let limit = AxisKinematicLimit::new(Some(5.), Some(30.), Some(30.), Some(300.)).unwrap();
    (
        TraversalPath::Line(path),
        AxisKinematicLimits::new(space, [limit]).unwrap(),
    )
}

/**
 * Configure a finite reactive operation.
 */
fn reactive(start: f64, end: f64) -> MotionOperation {
    let (path, limits) = geometry(start, end);
    MotionOperation::Reactive {
        path,
        limits,
        channel: 0,
        max_advance_velocity: 2.,
        max_retract_velocity: 2.,
    }
}

/**
 * Configure a traversal returning to its entry reference.
 */
fn traversal(start: f64, end: f64) -> MotionOperation {
    let (path, limits) = geometry(start, end);
    MotionOperation::Traversal {
        sequence: TraversalSequence {
            items: vec![TraversalItem {
                path,
                config: TraversalConfig {
                    periodic: None,
                    channel: 0,
                    max_duration: Duration::from_secs(10),
                    max_advance_velocity: 2.,
                    max_retract_velocity: 2.,
                    return_velocity: 2.,
                },
            }],
        },
        limits,
    }
}

/**
 * Prepare operations with matching stationary handoff positions.
 */
fn operations() -> Vec<MotionOperation> {
    vec![
        MotionOperation::Planned("G90 G01 X2 F120".into()),
        reactive(2., 4.),
        traversal(4., 6.),
        MotionOperation::Planned("G90 G01 X6 F120".into()),
    ]
}

/**
 * Build a controller around the observed bus and setup approval.
 */
fn build(
    operations: Vec<MotionOperation>,
    observations: &Arc<Observations>,
    compatible: impl FnMut(AxisOwnership) -> bool + Send + 'static,
) -> Result<Controller, Error> {
    let planned = operations
        .iter()
        .any(|operation| matches!(operation, MotionOperation::Planned(_)));
    let builder = Controller::builder(
        machine(),
        TestBus(Arc::clone(observations)),
        MotionConfig::operations(operations, compatible),
    )
    .scheduler(Scheduler);
    if planned {
        builder
            .dialect(|names| {
                boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
            })
            .build()
    } else {
        builder.build()
    }
}

/**
 * Wait for a bounded public observation.
 */
fn wait_until(mut predicate: impl FnMut() -> bool, message: &str) {
    let deadline = Instant::now() + TIMEOUT;
    while !predicate() {
        assert!(Instant::now() < deadline, "{message}");
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Wait until the selected operation is moving.
 */
fn wait_moving(cnc: &Controller, observations: &Observations, index: usize, kind: OperationKind) {
    wait_until(
        || {
            cnc.operation_status().is_some_and(|s| {
                s.index == index && s.kind == kind && s.state == Execution::Running
            }) && f64::from_bits(observations.velocity.load(Ordering::Acquire)).abs() > 0.5
        },
        "operation did not begin moving",
    );
}

/**
 * Pause and resume each operation kind without consuming its successor.
 */
#[test]
fn pause_resume_each_kind() {
    for (index, kind) in [
        (0, OperationKind::Planned),
        (1, OperationKind::Reactive),
        (2, OperationKind::Traversal),
    ] {
        let observations = Arc::new(Observations::default());
        let cnc = build(operations(), &observations, |_| true).unwrap();
        cnc.start().unwrap();
        wait_moving(&cnc, &observations, index, kind);
        cnc.pause().unwrap();
        let held = cnc.operation_status().unwrap();
        assert_eq!((held.index, held.kind, held.total), (index, kind, 4));
        assert_eq!(held.state, Execution::Paused);
        let position = observations.position.load(Ordering::Acquire);
        let exchange = observations.exchanges.load(Ordering::Acquire);
        wait_until(
            || observations.exchanges.load(Ordering::Acquire) > exchange + 3,
            "held bus stopped exchanging",
        );
        assert_eq!(observations.position.load(Ordering::Acquire), position);
        assert_eq!(cnc.operation_status().unwrap().index, index);
        cnc.resume().unwrap();
        wait_until(
            || {
                cnc.operation_status()
                    .is_some_and(|s| s.overall == Execution::Completed)
            },
            "sequence did not complete",
        );
        let done = cnc.operation_status().unwrap();
        assert_eq!(
            (done.index, done.kind, done.state, done.overall),
            (
                3,
                OperationKind::Planned,
                Execution::Completed,
                Execution::Completed
            )
        );
        assert!(done.fault.is_none());
        assert_eq!(
            f64::from_bits(observations.position.load(Ordering::Acquire)),
            6.
        );
        assert_eq!(cnc.traversal_status().unwrap().completed, 1);
        assert!(matches!(cnc.start(), Err(Error::Inhibited)));
        cnc.try_shutdown().unwrap();
        assert_eq!(observations.initializations.load(Ordering::Acquire), 1);
        assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
    }
}

/**
 * Stop each kind while moving and ensure no later operation activates.
 */
#[test]
fn stop_each_kind_is_terminal() {
    for (index, kind) in [
        (0, OperationKind::Planned),
        (1, OperationKind::Reactive),
        (2, OperationKind::Traversal),
    ] {
        let observations = Arc::new(Observations::default());
        let cnc = build(operations(), &observations, |_| true).unwrap();
        cnc.start().unwrap();
        wait_moving(&cnc, &observations, index, kind);
        cnc.stop().unwrap();
        let stopped = cnc.operation_status().unwrap();
        assert_eq!(
            (stopped.index, stopped.kind, stopped.overall),
            (index, kind, Execution::Stopped)
        );
        assert!(matches!(cnc.start(), Err(Error::Inhibited)));
        let exchange = observations.exchanges.load(Ordering::Acquire);
        wait_until(
            || observations.exchanges.load(Ordering::Acquire) > exchange + 3,
            "stopped bus did not exchange",
        );
        assert_eq!(cnc.operation_status().unwrap().index, index);
        assert_eq!(
            f64::from_bits(observations.velocity.load(Ordering::Acquire)),
            0.
        );
        cnc.try_shutdown().unwrap();
    }
}

/**
 * Invalid reactive demand brakes and prevents activation of the successor.
 */
#[test]
fn reactive_input_faults_are_terminal() {
    for demand in [2, 3, 4, 5] {
        let observations = Arc::new(Observations::default());
        let cnc = build(operations(), &observations, |_| true).unwrap();
        cnc.start().unwrap();
        wait_moving(&cnc, &observations, 1, OperationKind::Reactive);
        observations.demand.store(demand, Ordering::Release);
        wait_until(
            || {
                cnc.operation_status()
                    .is_some_and(|s| s.overall == Execution::Faulted)
            },
            "reactive fault not published",
        );
        let fault = cnc.operation_status().unwrap();
        assert_eq!((fault.index, fault.kind), (1, OperationKind::Reactive));
        assert_eq!(fault.fault, Some("INVALID_INPUT"));
        assert!(matches!(
            cnc.start(),
            Err(Error::Inhibited) | Err(Error::Fault) | Err(Error::Unavailable)
        ));
        assert_eq!(
            cnc.try_shutdown(),
            Err(ShutdownError::Motion("INVALID_INPUT"))
        );
        assert_eq!(
            f64::from_bits(observations.velocity.load(Ordering::Acquire)),
            0.
        );
    }
}

/**
 * Reject invalid programs and discontinuous entries before cyclic execution.
 */
#[test]
fn invalid_sequences_and_entries_are_rejected() {
    let (path, limits) = geometry(0., 1.);
    let invalid = vec![
        vec![],
        vec![MotionOperation::Planned("G01 X1".into())],
        vec![reactive(1., 2.)],
        vec![MotionOperation::Traversal {
            sequence: TraversalSequence::default(),
            limits,
        }],
        vec![MotionOperation::Reactive {
            path,
            limits: geometry(0., 1.).1,
            channel: 4,
            max_advance_velocity: 2.,
            max_retract_velocity: 2.,
        }],
    ];
    for (case, operations) in invalid.into_iter().enumerate() {
        let observations = Arc::new(Observations::default());
        assert!(
            matches!(
                build(operations, &observations, |_| true),
                Err(Error::Configuration)
            ),
            "invalid sequence case {case} was not rejected as a configuration error"
        );
        assert_eq!(observations.exchanges.load(Ordering::Acquire), 0);
        assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
    }
}

/**
 * A rejected successor must fault only after the admitted prefix settles.
 */
#[test]
fn rejects_discontinuous_successors_at_handoff() {
    for ops in [
        vec![
            MotionOperation::Planned("G90 G01 X2 F120".into()),
            reactive(3., 4.),
        ],
        vec![reactive(0., 2.), traversal(3., 4.)],
    ] {
        let observations = Arc::new(Observations::default());
        let cnc = build(ops, &observations, |_| true).unwrap();
        cnc.start().unwrap();
        wait_until(
            || {
                cnc.operation_status()
                    .is_some_and(|s| s.overall == Execution::Faulted)
            },
            "missing admission fault",
        );
        assert_eq!(
            cnc.try_shutdown(),
            Err(ShutdownError::Motion("INVALID_OPERATION"))
        );
        assert_eq!(
            f64::from_bits(observations.position.load(Ordering::Acquire)),
            2.
        );
    }
}

/**
 * Require approval before each activation and reject competing authority.
 */
#[test]
fn incompatible_ownership_and_competing_authority_are_rejected() {
    let observations = Arc::new(Observations::default());
    let approvals = Arc::new(AtomicUsize::new(0));
    let calls = approvals.clone();
    let cnc = build(
        vec![reactive(0., 1.), traversal(1., 2.)],
        &observations,
        move |slots| {
            assert!(slots.indices().eq([0]));
            calls.fetch_add(1, Ordering::Relaxed) == 0
        },
    )
    .unwrap();
    cnc.start().unwrap();
    wait_until(
        || {
            cnc.operation_status()
                .is_some_and(|s| s.overall == Execution::Faulted)
        },
        "missing ownership fault",
    );
    assert_eq!(
        cnc.try_shutdown(),
        Err(ShutdownError::Motion("AXIS_OWNERSHIP"))
    );
    assert_eq!(approvals.load(Ordering::Relaxed), 2);
    assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);

    let observations = Arc::new(Observations::default());
    let result = Controller::builder(
        machine(),
        TestBus(Arc::clone(&observations)),
        MotionConfig::operations(operations(), |_| true),
    )
    .scheduler(Scheduler)
    .process_velocity(0)
    .build();
    assert!(matches!(result, Err(Error::Configuration)));
}

/**
 * Reject software velocity, program selection and mode commands in mixed mode.
 */
#[test]
fn mixed_mode_excludes_other_motion_authorities() {
    let observations = Arc::new(Observations::default());
    let cnc = build(operations(), &observations, |_| true).unwrap();
    assert!(matches!(cnc.resume(), Err(Error::Inhibited)));
    assert!(matches!(cnc.play_with_velocity(1.), Err(Error::Inhibited)));
    assert!(matches!(
        cnc.start_with(boundless_cnc::StartInputs::reactive_velocity(1.)),
        Err(Error::Inhibited)
    ));
    assert!(cnc.reactive().is_err());
    assert!(matches!(cnc.set_velocity(1.), Err(Error::Inhibited)));
    assert!(matches!(
        cnc.mode(boundless_cnc::Mode::Auto),
        Err(Error::Inhibited)
    ));
    assert!(cnc.compile("G90 G01 X1 F120".into()).is_err());
    cnc.start().unwrap();
    wait_moving(&cnc, &observations, 0, OperationKind::Planned);
    assert!(matches!(cnc.set_velocity(1.), Err(Error::Inhibited)));
    assert!(matches!(cnc.start(), Err(Error::Inhibited)));
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
}

/**
 * Planned execution does not read the reactive process channel.
 */
#[test]
fn planned_operation_ignores_invalid_process_input() {
    let observations = Arc::new(Observations::default());
    observations.demand.store(3, Ordering::Release);
    let cnc = build(
        vec![MotionOperation::Planned("G90 G01 X2 F120".into())],
        &observations,
        |_| true,
    )
    .unwrap();
    cnc.start().unwrap();
    wait_until(
        || {
            cnc.operation_status()
                .is_some_and(|s| s.overall == Execution::Completed)
        },
        "planned operation did not complete",
    );
    let status = cnc.operation_status().unwrap();
    assert_eq!(
        (status.index, status.total, status.kind),
        (0, 1, OperationKind::Planned)
    );
    assert_eq!(status.fault, None);
    assert!(cnc.traversal_status().is_none());
    assert_eq!(
        f64::from_bits(observations.position.load(Ordering::Acquire)),
        2.
    );
    cnc.try_shutdown().unwrap();
}

/** Reject invalid bounds before asking the source to produce any work. */
#[test]
fn invalid_stream_bounds_are_rejected_before_iteration() {
    for (queue, items) in [(0, 1), (257, 1), (1, 65_537)] {
        let ops = (0..1).map(|_| -> MotionOperation { panic!("premature iteration") });
        let config =
            MotionConfig::stream(boundless_sdk::OperationStream::new(ops, items), |_| true)
                .queue_capacity(queue);
        let result = Controller::builder(machine(), TestBus(Arc::default()), config)
            .scheduler(Scheduler)
            .build();
        assert!(matches!(result, Err(Error::Configuration)));
    }
}
