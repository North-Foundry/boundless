//! Verify scheduler preparation, startup rejection and terminal wait failures.

use super::recording_bus::{PERIOD, WAIT_FAILED, fixture};
use boundless_cnc::{
    Controller, CycleScheduler, Error, SchedulingError, SchedulingStatus, ShutdownError,
};
use std::{
    sync::{
        atomic::Ordering,
        mpsc::{SyncSender, sync_channel},
    },
    thread::{self, ThreadId},
    time::{Duration, Instant},
};

const DENIED: SchedulingError = SchedulingError::Backend("setup rejected");

struct TestScheduler {
    started: SyncSender<(ThreadId, Duration)>,
    reject_start: bool,
    reject_wait: bool,
}

impl CycleScheduler for TestScheduler {
    /**
     * Report which thread performed setup and optionally reject startup.
     */
    fn prepare(&mut self, period: Duration) -> Result<SchedulingStatus, SchedulingError> {
        self.started
            .try_send((thread::current().id(), period))
            .unwrap();
        if self.reject_start {
            return Err(DENIED);
        }
        Ok(SchedulingStatus {
            policy: "test_backend",
            fallback: None,
        })
    }

    /**
     * Simulate a normal deadline wait or a runtime timer failure.
     */
    fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError> {
        if self.reject_wait {
            return Err(WAIT_FAILED);
        }
        thread::sleep(deadline.saturating_duration_since(Instant::now()));
        Ok(())
    }
}

/**
 * The caller sees the policy prepared on the dedicated worker before startup returns.
 */
#[test]
fn injected_scheduler_prepares_the_worker_and_reports_effective_policy() {
    let (configuration, bus, _) = fixture();
    let (started, report) = sync_channel(1);
    let scheduler: Box<dyn CycleScheduler> = Box::new(TestScheduler {
        started,
        reject_start: false,
        reject_wait: false,
    });
    let cnc = Controller::builder(configuration, bus, boundless_cnc::MotionConfig::default())
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(scheduler)
        .build()
        .unwrap();
    let (worker, period) = report.try_recv().unwrap();
    assert_ne!(worker, thread::current().id());
    assert_eq!(period, PERIOD);
    assert_eq!(cnc.scheduling().policy, "test_backend");
    assert_eq!(
        cnc.registry().read("/machine/scheduling/policy").unwrap(),
        "test_backend"
    );
    cnc.try_shutdown().unwrap();
}

/**
 * A rejected scheduler prevents exchanges and cleans up initialized drives.
 */
#[test]
fn scheduler_startup_error_releases_bus_without_an_exchange() {
    let (configuration, bus, calls) = fixture();
    let (started, _report) = sync_channel(1);
    let result = Controller::builder(configuration, bus, boundless_cnc::MotionConfig::default())
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(TestScheduler {
            started,
            reject_start: true,
            reject_wait: false,
        })
        .build();
    assert!(matches!(result, Err(Error::Scheduling(DENIED))));
    assert_eq!(calls.exchanges.load(Ordering::Relaxed), 0);
    assert_eq!(calls.shutdowns.load(Ordering::Relaxed), 1);
}

/**
 * A broken deadline wait disarms the bus and reports a terminal fault.
 */
#[test]
fn scheduler_wait_error_disarms_and_latches_fault() {
    let (configuration, bus, calls) = fixture();
    let (started, _report) = sync_channel(1);
    let cnc = Controller::builder(configuration, bus, boundless_cnc::MotionConfig::default())
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(TestScheduler {
            started,
            reject_start: false,
            reject_wait: true,
        })
        .build()
        .unwrap();
    assert_eq!(
        cnc.try_shutdown(),
        Err(ShutdownError::Scheduling(WAIT_FAILED))
    );
    assert_eq!(
        cnc.registry().read("/cnc/fault").unwrap(),
        "SCHEDULER_FAULT"
    );
    assert_eq!(calls.exchanges.load(Ordering::Relaxed), 0);
    assert_eq!(calls.shutdowns.load(Ordering::Relaxed), 1);
}
