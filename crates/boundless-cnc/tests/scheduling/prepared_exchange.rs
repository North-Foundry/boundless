//! Verify that prepared setpoints are acknowledged and published only after exchange.

use super::recording_bus::{Calls, WAIT_FAILED, fixture};
use boundless_cnc::{
    Controller, CycleScheduler, Mode, SchedulingError, SchedulingStatus, ShutdownError,
};
use std::{
    sync::{
        Arc,
        atomic::Ordering,
        mpsc::{Receiver, RecvTimeoutError, SyncSender, sync_channel},
    },
    thread,
    time::{Duration, Instant},
};

struct CycleGate {
    entered: SyncSender<()>,
    release: Receiver<()>,
    remaining: u8,
}

impl CycleScheduler for CycleGate {
    /**
     * Advertise the scripted clock.
     */
    fn prepare(&mut self, _period: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test_gate",
            fallback: None,
        })
    }

    /**
     * Hold the first two deadlines so the test can submit Play between exchanges.
     */
    fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError> {
        if self.remaining > 0 {
            self.remaining -= 1;
            let _ = self.entered.try_send(());
            let _ = self.release.recv_timeout(Duration::from_secs(5));
        }
        thread::sleep(deadline.saturating_duration_since(Instant::now()));
        Ok(())
    }
}

/**
 * Wait for a public state change with a deadline independent of cyclic time.
 */
fn expect_state(mut predicate: impl FnMut() -> bool) {
    let stop = Instant::now() + Duration::from_secs(5);
    while !predicate() {
        assert!(Instant::now() < stop, "state change timed out");
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Select a real motion program before letting Play reach the cyclic worker.
 */
fn select_auto(controller: &Controller) {
    let program = controller.compile("G90 G01 X5 F600".into()).unwrap();
    controller
        .download_auto("user/schedule-test.bl".into(), program)
        .unwrap();
    controller.mode(Mode::Auto).unwrap();
}

/**
 * A command submitted while waiting does not apply to the already prepared
 * exchange, and Play cannot acknowledge before the following exchange.
 */
#[test]
fn play_waits_for_the_exchange_that_carries_its_prepared_state() {
    let (config, bus, calls) = fixture();
    let (entered, waiting) = sync_channel(1);
    let (resume, release) = sync_channel(1);
    let controller = Controller::builder(config, bus, boundless_cnc::MotionConfig::default())
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(CycleGate {
            entered,
            release,
            remaining: 2,
        })
        .build()
        .unwrap();
    let timeout = Duration::from_secs(5);
    waiting.recv_timeout(timeout).unwrap();
    select_auto(&controller);
    let (reply, result) = sync_channel(1);
    let operator = controller.clone();
    let play = thread::spawn(move || {
        let _ = reply.send(operator.play());
    });
    let registry = controller.registry();
    expect_state(|| registry.read("/cnc/commands/play").unwrap() == false);
    resume.send(()).unwrap();
    waiting.recv_timeout(timeout).unwrap();
    assert_eq!(calls.exchanges.load(Ordering::Relaxed), 1);
    assert!(matches!(
        result.recv_timeout(Duration::from_millis(25)),
        Err(RecvTimeoutError::Timeout)
    ));
    resume.send(()).unwrap();
    result.recv_timeout(timeout).unwrap().unwrap();
    assert!(calls.exchanges.load(Ordering::Relaxed) >= 2);
    play.join().unwrap();
    controller.try_shutdown().unwrap();
}

struct FailAfterMoving(Arc<Calls>);

impl CycleScheduler for FailAfterMoving {
    /**
     * Report the scripted scheduler's effective policy before motion begins.
     */
    fn prepare(&mut self, _period: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test_motion_failure",
            fallback: None,
        })
    }

    /**
     * Fail the first wait after observing real movement on the bus.
     */
    fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError> {
        if f64::from_bits(self.0.actual_x.load(Ordering::Relaxed)) > 0.1 {
            return Err(WAIT_FAILED);
        }
        thread::sleep(deadline.saturating_duration_since(Instant::now()));
        Ok(())
    }
}

/**
 * After a deadline failure during motion, retain the last exchanged command
 * in the registry rather than publishing the next prepared position.
 */
#[test]
fn scheduler_fault_does_not_publish_an_unsent_setpoint() {
    let (config, bus, calls) = fixture();
    let controller = Controller::builder(config, bus, boundless_cnc::MotionConfig::default())
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(FailAfterMoving(calls.clone()))
        .build()
        .unwrap();
    select_auto(&controller);
    controller.play().unwrap();
    let registry = controller.registry();
    expect_state(|| registry.read("/cnc/fault").unwrap() == "SCHEDULER_FAULT");
    assert_eq!(
        controller.try_shutdown(),
        Err(ShutdownError::Scheduling(WAIT_FAILED))
    );
    let last = f64::from_bits(calls.actual_x.load(Ordering::Relaxed));
    assert!(last > 0.1);
    assert_eq!(
        registry.read("/motion/axes/X/commanded").unwrap().as_f64(),
        Some(last)
    );
    assert_eq!(
        registry.read("/motion/axes/X/actual").unwrap().as_f64(),
        Some(last)
    );
}
