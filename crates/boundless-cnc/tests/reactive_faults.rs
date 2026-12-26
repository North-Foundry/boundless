//! Exercise reactive motion through the production controller and a scripted virtual HAL.

use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, DriveFault, DriveState, Error, Feedback,
    Limits, SchedulingError, SchedulingStatus, Setpoint, ShutdownError,
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
        mpsc::{SyncSender, sync_channel},
    },
    thread,
    time::{Duration, Instant},
};

const TIMEOUT: Duration = Duration::from_secs(5);

#[derive(Default)]
struct Observations {
    commands: Mutex<Vec<[Setpoint; 2]>>,
    fail_exchange: AtomicBool,
    fail_wait: AtomicBool,
    lag: AtomicBool,
    shutdowns: AtomicUsize,
}

struct RecordingBus {
    inner: VirtualBus,
    observations: Arc<Observations>,
    moving: Option<SyncSender<()>>,
    failure: u8,
}

impl Bus for RecordingBus {
    /**
     * Initialize the virtual drives at their configured origins.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        period: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, period, feedback)
    }

    /**
     * Record complete commands and optionally corrupt a subsequent exchange.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        let mut history = self.observations.commands.lock().unwrap();
        if self.observations.fail_exchange.load(Ordering::Acquire) {
            feedback[0].position = 999.;
            match self.failure {
                0 => return Err(DriveFault::Axis(1)),
                1 => feedback[1].position = f64::NAN,
                2 => feedback[1].velocity = f64::INFINITY,
                _ => feedback[1].state = DriveState::Faulted,
            }
            return Ok(());
        }
        let result = self.inner.exchange(commands, outputs, feedback, inputs);
        if result.is_ok() {
            if self.observations.lag.load(Ordering::Acquire) {
                feedback[1].position -= 0.1;
            }
            if history.len() < 30_000 {
                history.push([commands[0], commands[1]]);
            }
            if commands[1].velocity >= 1.
                && let Some(sender) = self.moving.take()
            {
                let _ = sender.try_send(());
            }
        }
        result
    }

    /**
     * Count output disable operations.
     */
    fn shutdown(&mut self) {
        self.inner.shutdown();
        self.observations.shutdowns.fetch_add(1, Ordering::Release);
    }
}

struct ScriptedScheduler(Arc<Observations>);

impl CycleScheduler for ScriptedScheduler {
    /**
     * Install the test scheduling policy.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "reactive_test",
            fallback: None,
        })
    }

    /**
     * Fail only after the test has observed motion and armed the failure.
     */
    fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError> {
        if self.0.fail_wait.load(Ordering::Acquire) {
            return Err(SchedulingError::Backend("reactive wait failed"));
        }
        thread::sleep(deadline.saturating_duration_since(Instant::now()));
        Ok(())
    }
}

/**
 * Configure a middle speed range with a stationary second machine coordinate.
 */
fn configuration() -> Configuration {
    Configuration {
        id: "reactive-faults".into(),
        axes: vec![
            Axis {
                id: "X".into(),
                initial: 7.,
            },
            Axis {
                id: "U".into(),
                initial: -3.,
            },
        ],
        limits: Limits {
            velocity: 5.,
            acceleration: 20.,
            jerk: 200.,
            cycle: Duration::from_millis(1),
        },
    }
}

/**
 * Build a recording bus and a notification for the first moving exchange.
 */
fn fixture(
    failure: u8,
) -> (
    RecordingBus,
    Arc<Observations>,
    std::sync::mpsc::Receiver<()>,
) {
    let observations = Arc::new(Observations::default());
    let (moving, received) = sync_channel(1);
    let bus = RecordingBus {
        inner: VirtualBus::default(),
        observations: observations.clone(),
        moving: Some(moving),
        failure,
    };
    (bus, observations, received)
}

/**
 * Wait for terminal publication without assuming a particular thread interleaving.
 */
fn wait_fault(controller: &Controller, code: &str) {
    let registry = controller.registry();
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if registry.read("/cnc/fault").unwrap() == code {
            return;
        }
        assert!(Instant::now() < deadline, "fault {code} was not published");
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * All forms of drive failure preserve the last valid exchange and disable outputs.
 */
#[test]
fn hardware_faults_preserve_last_valid_sample() {
    for failure in 0..4 {
        let (bus, observations, moving) = fixture(failure);
        let controller = Controller::builder(
            configuration(),
            bus,
            boundless_cnc::MotionConfig::Reactive { axis: 1 },
        )
        .build()
        .unwrap();
        controller.set_velocity(4.).unwrap();
        moving.recv_timeout(TIMEOUT).unwrap();
        observations.fail_exchange.store(true, Ordering::Release);
        wait_fault(&controller, "DRIVE_FAULT");
        assert_eq!(
            controller.try_shutdown(),
            Err(ShutdownError::Motion("DRIVE_FAULT"))
        );
        let history = observations.commands.lock().unwrap();
        let last = history.last().unwrap();
        let registry = controller.registry();
        assert_eq!(
            registry.read("/motion/axes/X/actual").unwrap().as_f64(),
            Some(last[0].position)
        );
        assert_eq!(
            registry.read("/motion/axes/U/actual").unwrap().as_f64(),
            Some(last[1].position)
        );
        assert!(
            history
                .iter()
                .all(|batch| batch[0].position == 7. && batch[0].velocity == 0.)
        );
        assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
    }
}

/**
 * A scheduler failure during motion reports the last exchanged command.
 */
#[test]
fn scheduler_fault_disables_without_exchanging_the_next_command() {
    let (bus, observations, moving) = fixture(0);
    let controller = Controller::builder(
        configuration(),
        bus,
        boundless_cnc::MotionConfig::Reactive { axis: 1 },
    )
    .scheduler(ScriptedScheduler(observations.clone()))
    .cycle_timing(|_| {})
    .build()
    .unwrap();
    controller.set_velocity(4.).unwrap();
    moving.recv_timeout(TIMEOUT).unwrap();
    observations.fail_wait.store(true, Ordering::Release);
    wait_fault(&controller, "SCHEDULER_FAULT");
    assert_eq!(
        controller.try_shutdown(),
        Err(ShutdownError::Scheduling(SchedulingError::Backend(
            "reactive wait failed"
        )))
    );
    let history = observations.commands.lock().unwrap();
    let last = history.last().unwrap();
    let registry = controller.registry();
    assert_eq!(
        registry.read("/motion/axes/U/commanded").unwrap().as_f64(),
        Some(last[1].position)
    );
    assert_eq!(
        registry.read("/motion/axes/U/actual").unwrap().as_f64(),
        Some(last[1].position)
    );
    assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
}

/**
 * Observe timing boundaries while a reactive controller exchanges commands.
 */
#[test]
fn timing_callback_observes_completed_cycles() {
    let (bus, observations, moving) = fixture(0);
    let (sender, samples) = sync_channel(4);
    let controller = Controller::builder(
        configuration(),
        bus,
        boundless_cnc::MotionConfig::Reactive { axis: 1 },
    )
    .scheduler(ScriptedScheduler(observations))
    .cycle_timing(move |tick| {
        let _ = sender.try_send(tick);
    })
    .build()
    .unwrap();
    controller.set_velocity(4.).unwrap();
    moving.recv_timeout(TIMEOUT).unwrap();
    let first = samples.recv_timeout(TIMEOUT).unwrap();
    let second = samples.recv_timeout(TIMEOUT).unwrap();
    controller.try_shutdown().unwrap();
    for tick in [first, second] {
        assert!(tick.sleep_started <= tick.woke);
        assert!(tick.woke <= tick.exchange_started);
        assert!(tick.exchange_started <= tick.finished);
    }
    assert!(first.finished <= second.sleep_started);
    assert!(first.deadline < second.deadline);
}

/**
 * Shutdown while moving exchanges braking commands and disables at rest.
 */
#[test]
fn shutdown_brakes_before_disabling() {
    let (bus, observations, moving) = fixture(0);
    let controller = Controller::builder(
        configuration(),
        bus,
        boundless_cnc::MotionConfig::Reactive { axis: 1 },
    )
    .build()
    .unwrap();
    controller.set_velocity(4.).unwrap();
    moving.recv_timeout(TIMEOUT).unwrap();
    assert_eq!(controller.try_shutdown(), Ok(()));
    let history = observations.commands.lock().unwrap();
    let peak = history
        .iter()
        .map(|batch| batch[1].velocity)
        .fold(0., f64::max);
    assert!(peak >= 1.);
    assert_eq!(history.last().unwrap()[1].velocity, 0.);
    assert!(
        history
            .iter()
            .any(|batch| batch[1].velocity > 0. && batch[1].velocity < peak)
    );
    assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
}

/**
 * Program commands are unavailable on a reactive controller.
 */
#[test]
fn reactive_rejects_program_commands() {
    let (bus, _, _) = fixture(0);
    let planned = Controller::builder(configuration(), bus, boundless_cnc::MotionConfig::default())
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .build()
        .unwrap();
    let program = planned.compile("G01 X1 F60".into()).unwrap();
    let auto = planned.compile("G01 X1 F60".into()).unwrap();
    assert!(matches!(planned.set_velocity(1.), Err(Error::Inhibited)));
    let (bus, _, _) = fixture(0);
    let reactive = Controller::builder(
        configuration(),
        bus,
        boundless_cnc::MotionConfig::Reactive { axis: 1 },
    )
    .build()
    .unwrap();
    assert!(matches!(
        reactive.download_mdi(program),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        reactive.download_auto("user/test.bl".into(), auto),
        Err(Error::Inhibited)
    ));
    reactive.try_shutdown().unwrap();
    planned.try_shutdown().unwrap();
}

/**
 * A stop waits for lagging feedback to catch the stationary reference.
 */
#[test]
fn stop_waits_until_feedback_lag_clears() {
    let (bus, observations, moving) = fixture(0);
    let controller = Controller::builder(
        configuration(),
        bus,
        boundless_cnc::MotionConfig::Reactive { axis: 1 },
    )
    .build()
    .unwrap();
    controller.set_velocity(4.).unwrap();
    moving.recv_timeout(TIMEOUT).unwrap();
    observations.lag.store(true, Ordering::Release);
    let (reply, result) = sync_channel(1);
    let operator = controller.clone();
    let worker = thread::spawn(move || {
        let _ = reply.send(operator.stop());
    });
    let deadline = Instant::now() + TIMEOUT;
    loop {
        let history = observations.commands.lock().unwrap();
        if history.last().is_some_and(|batch| batch[1].velocity == 0.) {
            break;
        }
        drop(history);
        assert!(Instant::now() < deadline, "braking did not reach rest");
        thread::sleep(Duration::from_millis(1));
    }
    assert!(matches!(
        result.try_recv(),
        Err(std::sync::mpsc::TryRecvError::Empty)
    ));
    observations.lag.store(false, Ordering::Release);
    result.recv_timeout(TIMEOUT).unwrap().unwrap();
    worker.join().unwrap();
    controller.try_shutdown().unwrap();
}
