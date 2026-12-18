use std::{
    thread,
    time::{Duration, Instant},
};

use boundless_scheduling::{CycleScheduler, RealtimePolicy, RealtimeScheduler, SchedulingError};

const PERIOD: Duration = Duration::from_millis(1);
const BUDGET: Duration = Duration::from_micros(250);

/**
 * Invalid priorities and budgets fail even when native fallback is allowed.
 */
#[test]
fn rejects_invalid_settings_without_fallback() {
    for policy in [RealtimePolicy::BestEffort, RealtimePolicy::Required] {
        for (priority, budget) in [
            (0, BUDGET),
            (100, BUDGET),
            (40, Duration::ZERO),
            (40, PERIOD),
        ] {
            let mut scheduler = RealtimeScheduler::new(policy, priority, budget);
            assert!(matches!(
                scheduler.prepare(PERIOD),
                Err(SchedulingError::Configuration(_))
            ));
        }
    }
}

/**
 * Report the effective policy and honor a deadline on the owning thread.
 * Native policy setup may require permissions unavailable in a test process.
 */
#[test]
fn best_effort_reports_policy_and_waits_until_deadline() {
    thread::spawn(|| {
        let mut scheduler = RealtimeScheduler::new(RealtimePolicy::BestEffort, 40, BUDGET);
        let status = scheduler.prepare(PERIOD).unwrap();
        assert_eq!(status.policy == "portable", status.fallback.is_some());
        let deadline = Instant::now() + PERIOD;
        scheduler.wait_until(deadline).unwrap();
        assert!(Instant::now() >= deadline);
    })
    .join()
    .unwrap();
}
