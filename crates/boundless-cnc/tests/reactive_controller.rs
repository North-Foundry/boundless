use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, DriveFault, DriveState, Error, Feedback,
    Limits, Mode, SchedulingError, SchedulingStatus, Setpoint, ShutdownError,
};
use std::{
    sync::{Arc, Condvar, Mutex},
    time::{Duration, Instant},
};

const TIMEOUT: Duration = Duration::from_secs(8);
const VELOCITY: f64 = 10.;

// Logical time advances by the configured period on each exchange.
struct Scheduler;

impl CycleScheduler for Scheduler {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test",
            fallback: None,
        })
    }

    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        std::thread::sleep(Duration::from_micros(200));
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
struct Exchange {
    command: [Setpoint; 2],
    feedback: [Feedback; 2],
    delayed: bool,
}

#[derive(Default)]
struct Log {
    exchanges: Vec<Exchange>,
    shutdown: bool,
}

#[derive(Clone, Default)]
struct Trace(Arc<(Mutex<Log>, Condvar)>);

impl Trace {
    fn wait(&self, predicate: impl Fn(&Exchange) -> bool) -> Exchange {
        let deadline = Instant::now() + TIMEOUT;
        let (lock, changed) = &*self.0;
        let mut log = lock.lock().unwrap();
        loop {
            if let Some(exchange) = log.exchanges.last().filter(|e| predicate(e)) {
                return *exchange;
            }
            let remaining = deadline
                .checked_duration_since(Instant::now())
                .expect("timed out waiting for an exchange");
            log = changed.wait_timeout(log, remaining).unwrap().0;
        }
    }

    fn exchanges(&self) -> Vec<Exchange> {
        self.0.0.lock().unwrap().exchanges.clone()
    }
}

// Follow commands exactly except for a short velocity lag at generated rest.
struct SimBus {
    trace: Trace,
    lag: usize,
    remaining: usize,
    was_moving: bool,
}

impl SimBus {
    fn new(trace: Trace, lag: usize) -> Self {
        Self {
            trace,
            lag,
            remaining: 0,
            was_moving: false,
        }
    }
}

impl Bus for SimBus {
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

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        _outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        _inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        let mut delayed = false;
        if commands[1].velocity == 0. && self.was_moving {
            self.remaining = self.lag;
        }
        self.was_moving = commands[1].velocity != 0.;
        for (drive, command) in feedback.iter_mut().zip(commands) {
            drive.position = command.position;
            if command.velocity == 0. && drive.velocity != 0. && self.remaining > 0 {
                self.remaining -= 1;
                delayed = true;
                // Keep the last moving velocity until the delayed feedback settles.
            } else {
                drive.velocity = command.velocity;
            }
        }
        let (lock, changed) = &*self.trace.0;
        let mut log = lock.lock().unwrap();
        if log.exchanges.len() < 30_000 {
            log.exchanges.push(Exchange {
                command: [commands[0], commands[1]],
                feedback: [feedback[0], feedback[1]],
                delayed,
            });
        }
        changed.notify_all();
        Ok(())
    }

    fn shutdown(&mut self) {
        self.trace.0.0.lock().unwrap().shutdown = true;
        self.trace.0.1.notify_all();
    }
}

fn configuration() -> Configuration {
    Configuration {
        id: "reactive-test".into(),
        axes: vec![
            Axis {
                id: "X".into(),
                initial: 7.,
            },
            Axis {
                id: "Y".into(),
                initial: -3.,
            },
        ],
        limits: Limits {
            velocity: VELOCITY,
            acceleration: 100.,
            jerk: 1000.,
            cycle: Duration::from_millis(1),
        },
    }
}

fn controller(axis: usize, trace: &Trace, lag: usize) -> Controller {
    Controller::builder(
        configuration(),
        SimBus::new(trace.clone(), lag),
        boundless_cnc::MotionConfig::Reactive { axis },
    )
    .scheduler(Scheduler)
    .cycle_timing(|_| {})
    .build()
    .unwrap()
}

fn at_velocity(trace: &Trace, velocity: f64) -> Exchange {
    trace.wait(|e| (e.command[1].velocity - velocity).abs() < 1e-9)
}

#[test]
fn signed_updates_reverse_and_saturate_without_moving_other_axis() {
    let trace = Trace::default();
    let cnc = controller(1, &trace, 0);
    let initial = trace.wait(|_| true);
    assert_eq!(initial.command[1].position, -3.);
    assert_eq!(initial.command[1].velocity, 0.);
    let state = cnc.registry();
    for command in [
        "play",
        "pause",
        "stop",
        "download",
        "mode/auto",
        "mode/manual",
        "mode/mdi",
    ] {
        assert_eq!(
            state.read(&format!("/cnc/commands/{command}")).unwrap(),
            false
        );
    }
    assert!(matches!(cnc.play(), Err(Error::Inhibited)));
    assert!(matches!(cnc.pause(), Err(Error::Inhibited)));
    assert!(matches!(cnc.stop(), Err(Error::Inhibited)));
    assert!(matches!(cnc.mode(Mode::Auto), Err(Error::Inhibited)));
    assert!(cnc.compile("G90".into()).is_err());

    cnc.set_velocity(1000.).unwrap();
    let forward = at_velocity(&trace, VELOCITY);
    assert!(forward.command[1].position > -3.);
    cnc.set_velocity(4.).unwrap();
    let slower = at_velocity(&trace, 4.);
    assert!(slower.command[1].position > forward.command[1].position);
    cnc.set_velocity(-1000.).unwrap();
    let backward = at_velocity(&trace, -VELOCITY);
    cnc.set_velocity(0.).unwrap();
    at_velocity(&trace, 0.);
    // A zero target remains running and can be updated.
    cnc.set_velocity(-2.).unwrap();
    at_velocity(&trace, -2.);
    cnc.stop().unwrap();
    let exchanges = trace.exchanges();
    assert!(
        exchanges
            .iter()
            .all(|e| e.command[0].position == 7. && e.command[0].velocity == 0.)
    );
    assert!(
        exchanges
            .iter()
            .all(|e| e.command[1].velocity.abs() <= VELOCITY + 1e-9)
    );
    // A reversal must respect the per-tick acceleration bound, including
    // the two exchanges on either side of the zero crossing.
    let limits = configuration().limits;
    let max_change = limits.acceleration * limits.cycle.as_secs_f64();
    for pair in exchanges.windows(2) {
        assert!(
            (pair[1].command[1].velocity - pair[0].command[1].velocity).abs() <= max_change + 1e-9
        );
    }
    assert!(backward.command[1].velocity < 0.);
    cnc.try_shutdown().unwrap();
}

#[test]
fn pause_resume_stop_and_restart_wait_for_feedback() {
    let trace = Trace::default();
    let cnc = controller(1, &trace, 5);
    cnc.set_velocity(6.).unwrap();
    at_velocity(&trace, 6.);
    assert!(matches!(cnc.play(), Err(Error::Inhibited)));
    cnc.pause().unwrap();
    assert_eq!(cnc.registry().read("/cnc/execution").unwrap(), "paused");
    assert_eq!(cnc.registry().read("/cnc/commands/play").unwrap(), true);
    assert!(matches!(cnc.set_velocity(1.), Err(Error::Inhibited)));
    assert!(matches!(cnc.pause(), Err(Error::Inhibited)));
    let held = trace.wait(|e| e.command[1].velocity == 0. && e.feedback[1].velocity == 0.);
    assert!(
        trace
            .exchanges()
            .iter()
            .any(|e| e.delayed && e.feedback[1].velocity != 0.)
    );
    cnc.play().unwrap();
    let resumed = at_velocity(&trace, 6.);
    assert!(resumed.command[1].position > held.command[1].position);
    cnc.stop().unwrap();
    assert_eq!(cnc.registry().read("/cnc/execution").unwrap(), "stopped");
    let stopped = trace.wait(|e| e.command[1].velocity == 0. && e.feedback[1].velocity == 0.);
    assert!(matches!(cnc.play(), Err(Error::Inhibited)));
    assert!(matches!(cnc.stop(), Err(Error::Inhibited)));
    cnc.set_velocity(0.).unwrap();
    assert_eq!(
        cnc.registry()
            .read("/motion/axes/Y/commanded")
            .unwrap()
            .as_f64(),
        Some(stopped.command[1].position)
    );
    cnc.set_velocity(-3.).unwrap();
    let restarted = at_velocity(&trace, -3.);
    assert!(restarted.command[1].position < stopped.command[1].position);
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
    assert!(trace.0.0.lock().unwrap().shutdown);
}

#[test]
fn nonfinite_update_brakes_and_faults() {
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let trace = Trace::default();
        let cnc = controller(1, &trace, 0);
        cnc.set_velocity(5.).unwrap();
        at_velocity(&trace, 5.);
        assert!(matches!(cnc.set_velocity(invalid), Err(Error::Fault)));
        assert_eq!(
            cnc.registry().read("/cnc/fault").unwrap(),
            "INVALID_REQUEST"
        );
        assert_eq!(cnc.registry().read("/cnc/execution").unwrap(), "faulted");
        let last = *trace.exchanges().last().unwrap();
        assert_eq!(last.command[1].velocity, 0.);
        assert_eq!(last.feedback[1].velocity, 0.);
        assert_eq!(
            cnc.try_shutdown(),
            Err(ShutdownError::Motion("INVALID_REQUEST"))
        );
    }
}

#[test]
fn scheduler_preparation_failure_shuts_down_bus() {
    struct FailingScheduler;

    impl CycleScheduler for FailingScheduler {
        fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
            Err(SchedulingError::Backend("prepare failed"))
        }

        fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
            panic!("a failed scheduler must not run");
        }
    }

    let trace = Trace::default();
    assert!(matches!(
        Controller::builder(
            configuration(),
            SimBus::new(trace.clone(), 0),
            boundless_cnc::MotionConfig::Reactive { axis: 0 }
        )
        .scheduler(FailingScheduler)
        .cycle_timing(|_| {})
        .build(),
        Err(Error::Scheduling(SchedulingError::Backend(
            "prepare failed"
        )))
    ));
    let log = trace.0.0.lock().unwrap();
    assert!(log.shutdown);
    assert!(log.exchanges.is_empty());
}

#[test]
fn invalid_axis_and_limits_are_rejected() {
    for axis in [2, usize::MAX] {
        assert!(matches!(
            Controller::builder(
                configuration(),
                SimBus::new(Trace::default(), 0),
                boundless_cnc::MotionConfig::Reactive { axis }
            )
            .build(),
            Err(Error::Configuration)
        ));
    }
    for value in [0., -1., f64::NAN, f64::INFINITY] {
        for field in 0..3 {
            let mut config = configuration();
            match field {
                0 => config.limits.velocity = value,
                1 => config.limits.acceleration = value,
                _ => config.limits.jerk = value,
            }
            assert!(matches!(
                Controller::builder(
                    config,
                    SimBus::new(Trace::default(), 0),
                    boundless_cnc::MotionConfig::Reactive { axis: 0 }
                )
                .build(),
                Err(Error::Configuration)
            ));
        }
    }
    let mut config = configuration();
    config.limits.cycle = Duration::ZERO;
    assert!(matches!(
        Controller::builder(
            config,
            SimBus::new(Trace::default(), 0),
            boundless_cnc::MotionConfig::Reactive { axis: 0 }
        )
        .build(),
        Err(Error::Configuration)
    ));
}
