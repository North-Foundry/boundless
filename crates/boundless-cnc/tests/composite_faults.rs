//! Exercise composite execution through the production controller and virtual HAL.

use boundless_cnc::{
    Axis, AxisOwnership, Bus, Configuration, Controller, CycleScheduler, DriveFault, DriveState,
    Error, Feedback, Limits, Mode, SchedulingError, SchedulingStatus, Setpoint, ShutdownError,
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc::sync_channel,
    },
    thread,
    time::{Duration, Instant},
};

const TIMEOUT: Duration = Duration::from_secs(8);

#[derive(Default)]
struct Observations {
    commands: Mutex<Vec<[Setpoint; 3]>>,
    drive_failure: AtomicUsize,
    wait_failure: AtomicBool,
    drift: AtomicBool,
    noise: AtomicBool,
    shutdowns: AtomicUsize,
}

struct RecordingBus {
    inner: VirtualBus,
    observations: Arc<Observations>,
}

impl Bus for RecordingBus {
    fn initialize(
        &mut self,
        axes: &[Axis],
        period: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, period, feedback)
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        match self.observations.drive_failure.load(Ordering::Acquire) {
            0 => {}
            1 => {
                feedback[0].position = 999.;
                return Err(DriveFault::Axis(2));
            }
            2 => {
                feedback[2].position = f64::NAN;
                return Ok(());
            }
            3 => {
                feedback[2].state = DriveState::Faulted;
                return Ok(());
            }
            _ => unreachable!(),
        }
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        if self.observations.noise.load(Ordering::Acquire) {
            feedback[0].position += 5e-9;
        }
        if self.observations.drift.load(Ordering::Acquire) {
            feedback[1].position += 0.1;
        }
        let mut history = self.observations.commands.lock().unwrap();
        if history.len() < 30_000 {
            history.push(commands.try_into().unwrap());
        }
        Ok(())
    }

    fn shutdown(&mut self) {
        self.inner.shutdown();
        self.observations.shutdowns.fetch_add(1, Ordering::Release);
    }
}

struct Scheduler(Arc<Observations>);

impl CycleScheduler for Scheduler {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "composite_test",
            fallback: None,
        })
    }

    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        if self.0.wait_failure.load(Ordering::Acquire) {
            return Err(SchedulingError::Backend("composite wait failed"));
        }
        thread::sleep(Duration::from_millis(1));
        Ok(())
    }
}

fn configuration() -> Configuration {
    Configuration {
        id: "composite-faults".into(),
        axes: [("X", 7.), ("U", -3.), ("Z", 11.)]
            .into_iter()
            .map(|(id, initial)| Axis {
                id: id.into(),
                initial,
            })
            .collect(),
        limits: Limits {
            velocity: 10.,
            acceleration: 100.,
            jerk: 1000.,
            cycle: Duration::from_millis(1),
        },
    }
}

fn fixture() -> (RecordingBus, Arc<Observations>) {
    let observations = Arc::new(Observations::default());
    (
        RecordingBus {
            inner: VirtualBus::default(),
            observations: observations.clone(),
        },
        observations,
    )
}

fn planned() -> AxisOwnership {
    AxisOwnership::new(3, &[2, 0]).unwrap()
}

fn controller(
    bus: RecordingBus,
    observations: &Arc<Observations>,
    observe: impl FnMut(boundless_cnc::CycleTiming) + Send + 'static,
) -> Controller {
    Controller::builder(
        configuration(),
        bus,
        boundless_cnc::MotionConfig::composite(planned(), 1, |_, _| true),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .scheduler(Scheduler(observations.clone()))
    .cycle_timing(observe)
    .build()
    .unwrap()
}

fn ready(cnc: &Controller) {
    let program = cnc.compile("G91 G01 X10000 Z5000 F600".into()).unwrap();
    cnc.download_auto("user/long.bl".into(), program).unwrap();
    cnc.mode(Mode::Auto).unwrap();
}

fn wait_for(mut condition: impl FnMut() -> bool) {
    let deadline = Instant::now() + TIMEOUT;
    while !condition() {
        assert!(
            Instant::now() < deadline,
            "timed out waiting for controller"
        );
        thread::sleep(Duration::from_millis(1));
    }
}

fn moving(observations: &Observations) {
    wait_for(|| {
        observations
            .commands
            .lock()
            .unwrap()
            .last()
            .is_some_and(|batch| batch[0].velocity != 0. && batch[1].velocity != 0.)
    });
}

fn fault(cnc: &Controller, code: &str) {
    let registry = cnc.registry();
    wait_for(|| registry.read("/cnc/fault").unwrap() == code);
    assert_eq!(registry.read("/cnc/execution").unwrap(), "faulted");
}

fn last_feedback(cnc: &Controller, observations: &Observations, check_command: bool) {
    let history = observations.commands.lock().unwrap();
    let last = history.last().unwrap();
    let registry = cnc.registry();
    for (axis, command) in ["X", "U", "Z"].into_iter().zip(last) {
        for field in ["actual", "commanded"]
            .into_iter()
            .take(if check_command { 2 } else { 1 })
        {
            assert_eq!(
                registry
                    .read(&format!("/motion/axes/{axis}/{field}"))
                    .unwrap()
                    .as_f64(),
                Some(command.position)
            );
        }
    }
}

/** Relative runs keep the stationary command as their common origin. */
#[test]
fn repeated_relative_moves_do_not_accumulate_feedback_noise() {
    let (bus, observations) = fixture();
    observations.noise.store(true, Ordering::Release);
    let cnc = controller(bus, &observations, |_| {});
    let state = cnc.registry();
    cnc.download_mdi(cnc.compile("G91 G01 X1 F300".into()).unwrap())
        .unwrap();
    cnc.mode(Mode::Mdi).unwrap();
    wait_for(|| {
        state
            .read("/motion/axes/X/actual")
            .unwrap()
            .as_f64()
            .unwrap()
            > 7.
    });
    for expected in [8., 9.] {
        cnc.play().unwrap();
        wait_for(|| state.read("/cnc/execution").unwrap() == "completed");
        assert_eq!(state.read("/motion/axes/X/commanded").unwrap(), expected);
    }
    cnc.try_shutdown().unwrap();
}

/** A full second input must fail preflight before either child moves. */
#[test]
fn unsettled_second_activation_is_terminal_and_cannot_move_either_child() {
    let (bus, observations) = fixture();
    let cnc = controller(bus, &observations, |_| {});
    ready(&cnc);
    cnc.play_with_velocity(4.).unwrap();
    moving(&observations);
    cnc.stop().unwrap();
    let from = observations.commands.lock().unwrap().len() - 1;
    observations.drift.store(true, Ordering::Release);
    wait_for(|| observations.commands.lock().unwrap().len() > from + 2);
    assert!(matches!(cnc.play_with_velocity(-4.), Err(Error::Fault)));
    fault(&cnc, "UNSETTLED_REFERENCE");
    assert!(cnc.play().is_err());
    assert_eq!(
        cnc.try_shutdown(),
        Err(ShutdownError::Motion("UNSETTLED_REFERENCE"))
    );
    let history = observations.commands.lock().unwrap();
    assert!(history[from..].iter().all(|batch| *batch == history[from]));
    assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
}

#[test]
fn drive_faults_preserve_the_last_complete_exchange() {
    for failure in 1..=3 {
        let (bus, observations) = fixture();
        let cnc = controller(bus, &observations, |_| {});
        ready(&cnc);
        cnc.play_with_velocity(4.).unwrap();
        moving(&observations);
        if failure == 3 {
            cnc.stop().unwrap();
            cnc.play_with_velocity(-2.).unwrap();
            moving(&observations);
        }
        observations.drive_failure.store(failure, Ordering::Release);
        fault(&cnc, "DRIVE_FAULT");
        assert_eq!(
            cnc.try_shutdown(),
            Err(ShutdownError::Motion("DRIVE_FAULT"))
        );
        last_feedback(&cnc, &observations, false);
        assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
    }
}

#[test]
fn scheduler_fault_preserves_the_last_complete_exchange() {
    let (bus, observations) = fixture();
    let cnc = controller(bus, &observations, |_| {});
    ready(&cnc);
    cnc.play_with_velocity(4.).unwrap();
    moving(&observations);
    cnc.stop().unwrap();
    cnc.play_with_velocity(-2.).unwrap();
    moving(&observations);
    observations.wait_failure.store(true, Ordering::Release);
    fault(&cnc, "SCHEDULER_FAULT");
    assert_eq!(
        cnc.try_shutdown(),
        Err(ShutdownError::Scheduling(SchedulingError::Backend(
            "composite wait failed"
        )))
    );
    last_feedback(&cnc, &observations, true);
    assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
}

#[test]
fn invalid_live_velocity_brakes_both_sources() {
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let (bus, observations) = fixture();
        let cnc = controller(bus, &observations, |_| {});
        ready(&cnc);
        assert!(matches!(
            cnc.play_with_velocity(invalid),
            Err(Error::Configuration)
        ));
        cnc.play_with_velocity(4.).unwrap();
        moving(&observations);
        assert!(matches!(cnc.set_velocity(invalid), Err(Error::Fault)));
        fault(&cnc, "INVALID_REQUEST");
        let history = observations.commands.lock().unwrap();
        let last = history.last().unwrap();
        assert!(last.iter().all(|command| command.velocity == 0.));
        assert!(
            history
                .iter()
                .any(|batch| batch[0].velocity != 0. && batch[1].velocity != 0.)
        );
        drop(history);
        assert_eq!(
            cnc.try_shutdown(),
            Err(ShutdownError::Motion("INVALID_REQUEST"))
        );
        assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
    }
}

#[test]
fn shutdown_cancels_long_program_during_hold() {
    let (bus, observations) = fixture();
    let cnc = controller(bus, &observations, |_| {});
    ready(&cnc);
    assert!(matches!(cnc.set_velocity(1.), Err(Error::Inhibited)));
    cnc.play().unwrap();
    cnc.set_velocity(3.).unwrap();
    moving(&observations);
    assert!(matches!(cnc.play_with_velocity(2.), Err(Error::Inhibited)));
    cnc.pause().unwrap();
    assert!(matches!(cnc.set_velocity(1.), Err(Error::Inhibited)));
    // Keep the long producer held while the bounded stream fills.
    let before = observations.commands.lock().unwrap().len();
    wait_for(|| observations.commands.lock().unwrap().len() >= before + 50);
    cnc.try_shutdown().unwrap();
    let history = observations.commands.lock().unwrap();
    assert!(
        history
            .last()
            .unwrap()
            .iter()
            .all(|command| command.velocity == 0.)
    );
    assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
}

#[test]
fn timing_observer_records_ordered_exchanges() {
    let (bus, observations) = fixture();
    let (sender, samples) = sync_channel(4);
    let cnc = controller(bus, &observations, move |tick| {
        let _ = sender.try_send(tick);
    });
    let first = samples.recv_timeout(TIMEOUT).unwrap();
    let second = samples.recv_timeout(TIMEOUT).unwrap();
    cnc.try_shutdown().unwrap();
    for tick in [first, second] {
        assert!(tick.sleep_started <= tick.woke);
        assert!(tick.woke <= tick.exchange_started);
        assert!(tick.exchange_started <= tick.finished);
    }
    assert!(first.finished <= second.sleep_started);
    assert!(first.deadline < second.deadline);
}
