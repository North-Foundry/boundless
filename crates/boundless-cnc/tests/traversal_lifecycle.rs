//! Public controller integration tests for reactive traversal sequences.

use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, DriveFault, DriveState, Error, Feedback,
    Limits, MotionConfig, ProcessInputs, SchedulingError, SchedulingStatus, Setpoint,
    ShutdownError,
};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, InfeasibleRetractionPolicy, LinearPath,
    PeriodicRetractionConfig, RetractionDestination, TraversalConfig, TraversalItem,
    TraversalOutcome, TraversalPath, TraversalPhase, TraversalSequence,
};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU8, AtomicU64, AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const TIMEOUT: Duration = Duration::from_secs(8);
const PERIOD: Duration = Duration::from_millis(10);

struct Scheduler;

impl CycleScheduler for Scheduler {
    /**
     * Select the logical test scheduling policy.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "traversal_test",
            fallback: None,
        })
    }

    /**
     * Pace the test caller independently from the logical period.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        // Pace the worker so the caller can observe and interrupt it. Motion
        // time is always the configured period, independent of this delay.
        thread::sleep(Duration::from_millis(1));
        Ok(())
    }
}

#[derive(Default)]
struct Observations {
    exchanges: AtomicUsize,
    position: AtomicU64,
    velocity: AtomicU64,
    reversed: AtomicBool,
    held_axis_moved: AtomicBool,
    shutdown: AtomicBool,
    // 0: forward, 1: timeout once then forward, 2: missing, 3: NaN,
    // 4: stale, 5: out of range, 6: fail settlement after returning.
    mode: AtomicU8,
}

#[derive(Clone, Default)]
struct Trace(Arc<Observations>);

impl Trace {
    /**
     * Change the process image supplied by subsequent exchanges.
     */
    fn mode(&self, mode: u8) {
        self.0.mode.store(mode, Ordering::Release);
    }

    /**
     * Wait for a moving or stationary reference on X within a bounded time.
     */
    fn wait(&self, predicate: impl Fn(Setpoint) -> bool) -> Setpoint {
        let deadline = Instant::now() + TIMEOUT;
        loop {
            let velocity = f64::from_bits(self.0.velocity.load(Ordering::Acquire));
            let position = f64::from_bits(self.0.position.load(Ordering::Acquire));
            let command = Setpoint { position, velocity };
            if self.0.exchanges.load(Ordering::Acquire) > 0 && predicate(command) {
                return command;
            }
            assert!(
                Instant::now() < deadline,
                "timed out waiting for a setpoint"
            );
            thread::sleep(Duration::from_millis(1));
        }
    }
}

struct SimBus {
    trace: Trace,
    returning: bool,
}

impl SimBus {
    /**
     * Create a bus that follows commands and publishes atomic observations.
     */
    fn new(trace: &Trace) -> Self {
        Self {
            trace: trace.clone(),
            returning: false,
        }
    }
}

impl Bus for SimBus {
    /**
     * Initialize each simulated drive at its configured origin.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        _: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        for (drive, axis) in feedback.iter_mut().zip(axes) {
            drive.position = axis.initial;
            drive.velocity = 0.;
            drive.state = DriveState::Enabled;
        }
        Ok(())
    }

    /**
     * Follow the commands and publish bounded atomic observations.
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
        let observations = &self.trace.0;
        observations
            .position
            .store(commands[0].position.to_bits(), Ordering::Release);
        observations
            .velocity
            .store(commands[0].velocity.to_bits(), Ordering::Release);
        if commands[0].velocity < 0. {
            observations.reversed.store(true, Ordering::Release);
        }
        if commands[2].position != 0. || commands[2].velocity != 0. {
            observations.held_axis_moved.store(true, Ordering::Release);
        }
        observations.exchanges.fetch_add(1, Ordering::Release);
        let mode = self.trace.0.mode.load(Ordering::Acquire);
        // The first short demand times out. Switch only after its automatic
        // return has reached the common origin at rest.
        if mode == 1 || mode == 6 {
            self.returning |= commands[0].velocity < -1e-8;
            if self.returning && commands[0].position == 0. && commands[0].velocity == 0. {
                if mode == 1 {
                    self.trace.mode(0);
                } else {
                    feedback[0].position = 0.1;
                }
            } else if mode == 6
                && self.returning
                && commands[0].velocity == 0.
                && commands[0].position.abs() < 1e-8
            {
                feedback[0].position = 0.1;
            }
        }
        let value = match mode {
            1 => Some(0.01),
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
     * Record that the bus has disabled its outputs.
     */
    fn shutdown(&mut self) {
        self.trace.0.shutdown.store(true, Ordering::Release);
    }
}

/**
 * Configure three linear machine slots with limits above the path limits.
 */
fn machine() -> Configuration {
    Configuration {
        id: "traversal-test".into(),
        axes: ["X", "Y", "Z"]
            .map(|id| Axis {
                id: id.into(),
                initial: 0.,
            })
            .into(),
        limits: Limits {
            velocity: 10.,
            acceleration: 100.,
            jerk: 1000.,
            cycle: PERIOD,
        },
    }
}

/**
 * Create the Cartesian space used by the traversal fixtures.
 */
fn space() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
}

/**
 * Set per-axis path limits in the supplied coordinate order.
 */
fn bounds(space: AxisSpace) -> AxisKinematicLimits {
    let limit = AxisKinematicLimit::new(Some(5.), Some(30.), Some(30.), Some(300.)).unwrap();
    AxisKinematicLimits::new(space, [limit; 2]).unwrap()
}

/**
 * Configure a timed attempt with numeric channel zero.
 */
fn config() -> TraversalConfig {
    TraversalConfig {
        periodic: None,
        channel: 0,
        max_duration: Duration::from_secs(2),
        max_advance_velocity: 2.,
        max_retract_velocity: 2.,
        return_velocity: 2.,
    }
}

/**
 * Construct a line between two points in the supplied space.
 */
fn line(space: &AxisSpace, start: [f64; 2], end: [f64; 2]) -> LinearPath {
    LinearPath::new(space.position(start).unwrap(), space.position(end).unwrap()).unwrap()
}

/**
 * Pair a geometry with the default attempt configuration.
 */
fn item(path: TraversalPath) -> TraversalItem {
    TraversalItem {
        path,
        config: config(),
    }
}

/**
 * Create a line from the common origin along X.
 */
fn straight(length: f64) -> TraversalItem {
    item(TraversalPath::Line(line(&space(), [0., 0.], [length, 0.])))
}

/**
 * Build the public controller with a caller-provided compatibility check.
 */
fn build(
    items: Vec<TraversalItem>,
    trace: &Trace,
    compatible: impl FnOnce(boundless_cnc::AxisOwnership) -> bool,
) -> Result<Controller, Error> {
    Controller::builder(
        machine(),
        SimBus::new(trace),
        MotionConfig::traversals(TraversalSequence { items }, bounds(space()), compatible),
    )
    .scheduler(Scheduler)
    .build()
}

/**
 * Start a controller that accepts the mapped X and Y slots.
 */
fn controller(items: Vec<TraversalItem>, trace: &Trace) -> Controller {
    build(items, trace, |axes| axes.indices().all(|i| i < 2)).unwrap()
}

/**
 * Poll a condition until it is observed or the bounded wait expires.
 */
fn wait_until(mut predicate: impl FnMut() -> bool, message: &str) {
    let deadline = Instant::now() + TIMEOUT;
    while !predicate() {
        assert!(Instant::now() < deadline, "{message}");
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Return a published snapshot satisfying the requested condition.
 */
fn wait_status(
    cnc: &Controller,
    predicate: impl Fn(&boundless_sdk::TraversalSequenceStatus) -> bool,
) -> boundless_sdk::TraversalSequenceStatus {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if let Some(status) = cnc.traversal_status().filter(|status| predicate(status)) {
            return status;
        }
        assert!(
            Instant::now() < deadline,
            "traversal status was not published"
        );
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Wait for the controller to publish the specified fault code.
 */
fn wait_fault(cnc: &Controller, code: &str) {
    let registry = cnc.registry();
    wait_until(
        || registry.read("/cnc/fault").unwrap() == code,
        "fault was not published",
    );
}

#[test]
/**
 * Reject invalid setup before exchanging commands and release the bus.
 */
fn startup_rejects_invalid_paths_settings_and_machine_authority() {
    let s = space();
    let unknown = AxisSpace::builder()
        .linear("X")
        .linear("unknown")
        .build()
        .unwrap();
    let rotary = AxisSpace::builder()
        .linear("X")
        .rotary("Y")
        .build()
        .unwrap();
    let setup = || {
        MotionConfig::traversals(
            TraversalSequence {
                items: vec![straight(1.)],
            },
            bounds(space()),
            |_| true,
        )
    };
    let trace = Trace::default();
    let mut restricted = machine();
    restricted.limits.jerk = 10.;
    assert!(matches!(
        Controller::builder(restricted, SimBus::new(&trace), setup()).build(),
        Err(Error::Configuration)
    ));
    assert!(matches!(
        Controller::builder(machine(), SimBus::new(&trace), setup())
            .process_velocity(0)
            .build(),
        Err(Error::Configuration)
    ));
    let ordinary = Controller::builder(
        machine(),
        SimBus::new(&trace),
        MotionConfig::Reactive { axis: 0 },
    )
    .build()
    .unwrap();
    assert!(ordinary.traversal_status().is_none());
    ordinary.try_shutdown().unwrap();
    let mut invalid = vec![
        vec![],
        vec![item(TraversalPath::Polyline(vec![]))],
        vec![
            straight(1.),
            item(TraversalPath::Line(line(&s, [0.1, 0.], [1., 0.]))),
        ],
        vec![item(TraversalPath::Line(line(
            &unknown,
            [0., 0.],
            [1., 0.],
        )))],
        vec![item(TraversalPath::Line(line(&rotary, [0., 0.], [1., 1.])))],
    ];
    for field in 0..5 {
        let mut entry = straight(1.);
        match field {
            0 => entry.config.max_duration = Duration::ZERO,
            1 => entry.config.max_advance_velocity = f64::NAN,
            2 => entry.config.max_retract_velocity = -1.,
            3 => entry.config.return_velocity = 0.,
            _ => entry.config.channel = 4,
        }
        invalid.push(vec![entry]);
    }
    let mut other_channel = straight(2.);
    other_channel.config.channel = 1;
    invalid.push(vec![straight(1.), other_channel]);
    for items in invalid {
        let trace = Trace::default();
        assert!(matches!(
            build(items, &trace, |_| true),
            Err(Error::Configuration)
        ));
        assert!(trace.0.shutdown.load(Ordering::Acquire));
        assert_eq!(trace.0.exchanges.load(Ordering::Acquire), 0);
    }
    let trace = Trace::default();
    let mut called = false;
    assert!(matches!(
        build(vec![straight(1.)], &trace, |axes| {
            called = true;
            // The line tracker owns every mapped coordinate, including Y.
            assert!(axes.indices().eq([0, 1]));
            false
        }),
        Err(Error::Configuration)
    ));
    assert!(called);
    assert!(trace.0.shutdown.load(Ordering::Acquire));
}

#[test]
/**
 * Retry a timed out item after the next item succeeds.
 */
fn timed_out_item_rotates_and_retries_until_settled() {
    let trace = Trace::default();
    trace.mode(1);
    let cnc = controller(vec![straight(1.), straight(0.5)], &trace);
    cnc.play().unwrap();
    wait_status(&cnc, |s| s.completed == 2);
    let status = cnc.traversal_status().unwrap();
    assert_eq!(status.items[0].attempts, 2);
    assert_eq!(status.items[1].attempts, 1);
    assert!(status.items.iter().all(|i| i.completed));
    assert_eq!(status.active, None);
    assert_eq!(status.last_outcome, Some(TraversalOutcome::ReachedEnd));
    assert!(matches!(cnc.play(), Err(Error::Inhibited)));
    assert!(trace.0.reversed.load(Ordering::Acquire));
    assert!(!trace.0.held_axis_moved.load(Ordering::Acquire));
    cnc.try_shutdown().unwrap();
}

#[test]
/**
 * Keep the active attempt across a hold and stop without completing it.
 */
fn pause_resume_and_stop_preserve_attempt_without_marking_success() {
    let trace = Trace::default();
    let mut entry = straight(20.);
    entry.config.max_duration = Duration::from_secs(30);
    let cnc = controller(vec![entry], &trace);
    assert!(cnc.reactive().is_err());
    assert!(cnc.compile("G90".into()).is_err());
    assert!(matches!(
        cnc.mode(boundless_cnc::Mode::Auto),
        Err(Error::Inhibited)
    ));
    assert!(matches!(cnc.play_with_velocity(1.), Err(Error::Inhibited)));
    assert!(matches!(cnc.resume(), Err(Error::Inhibited)));
    cnc.play().unwrap();
    trace.wait(|b| b.velocity > 1.);
    assert!(matches!(cnc.set_velocity(1.), Err(Error::Inhibited)));
    cnc.pause().unwrap();
    let held = cnc.traversal_status().unwrap();
    assert_eq!(held.items[0].attempts, 1);
    assert!(!held.items[0].completed);
    let held_position = trace.wait(|b| b.velocity == 0.).position;
    cnc.resume().unwrap();
    trace.wait(|b| b.velocity > 1. && b.position > held_position);
    cnc.stop().unwrap();
    let stopped = cnc.traversal_status().unwrap();
    assert!(matches!(cnc.start(), Err(Error::Inhibited)));
    assert_eq!(stopped.items[0].attempts, 1);
    assert!(!stopped.items[0].completed);
    assert_eq!(cnc.registry().read("/cnc/execution").unwrap(), "stopped");
    cnc.try_shutdown().unwrap();
}

#[test]
/**
 * Brake and preserve an incomplete snapshot for invalid process images.
 */
fn invalid_process_images_brake_and_publish_terminal_status() {
    for mode in 2..=5 {
        let trace = Trace::default();
        let mut entry = straight(20.);
        entry.config.max_duration = Duration::from_secs(30);
        let cnc = controller(vec![entry], &trace);
        cnc.play().unwrap();
        trace.wait(|b| b.velocity > 1.);
        trace.mode(mode);
        wait_fault(&cnc, "INVALID_INPUT");
        let status = cnc.traversal_status().unwrap();
        assert_eq!(status.completed, 0);
        assert!(!status.items[0].completed);
        assert_eq!(
            cnc.try_shutdown(),
            Err(ShutdownError::Motion("INVALID_INPUT"))
        );
        assert_eq!(f64::from_bits(trace.0.velocity.load(Ordering::Acquire)), 0.);
        assert!(trace.0.shutdown.load(Ordering::Acquire));
    }
}

#[test]
/**
 * Observe a partial return, dwell, and resumed reactive phase.
 */
fn periodic_partial_retraction_and_dwell_are_observable() {
    let trace = Trace::default();
    let mut entry = straight(10.);
    entry.config.max_duration = Duration::from_secs(3);
    entry.config.periodic = Some(PeriodicRetractionConfig {
        destination: RetractionDestination::Distance(0.3),
        infeasible: InfeasibleRetractionPolicy::ReturnToOrigin,
        interval: Duration::from_millis(500),
        dwell: Duration::from_secs(2),
        return_velocity: 2.,
    });
    let cnc = controller(vec![entry], &trace);
    cnc.play().unwrap();
    let status = wait_status(&cnc, |s| {
        s.items[0].attempt.phase == TraversalPhase::PeriodicReturning
            && s.items[0].attempt.retraction.is_some()
    });
    let returning = status.items[0].attempt.retraction.unwrap();
    assert!(returning.nominal > 0. && returning.nominal < returning.trigger);
    wait_status(&cnc, |s| s.items[0].attempt.phase == TraversalPhase::Dwell);
    wait_status(&cnc, |s| {
        s.items[0]
            .attempt
            .retraction
            .is_some_and(|r| r.dwell_complete)
    });
    cnc.stop().unwrap();
    assert_eq!(cnc.traversal_status().unwrap().completed, 0);
    cnc.try_shutdown().unwrap();
}

#[test]
/**
 * Fault when feedback fails to settle at the common origin.
 */
fn failed_settlement_never_completes_an_item() {
    let trace = Trace::default();
    trace.mode(6);
    let mut entry = straight(1.);
    // A timeout forces a return to the common origin.
    entry.config.max_duration = Duration::from_millis(300);
    let cnc = controller(vec![entry], &trace);
    cnc.play().unwrap();
    wait_fault(&cnc, "SETTLE_TIMEOUT");
    let status = cnc.traversal_status().unwrap();
    assert_eq!(status.completed, 0);
    assert!(!status.items[0].completed);
    assert_eq!(
        cnc.try_shutdown(),
        Err(ShutdownError::Motion("SETTLE_TIMEOUT"))
    );
}
