//! Periodic return and dwell on the existing mirrored CNC worker.

use crate::{
    CycleScheduler, CycleTiming,
    cycle::{
        Action, MotionExecution,
        reactive::traversal::{
            InfeasibleRetractionPolicy, PeriodicRetractionConfig, RetractionDestination,
            RetractionPolicyExt, TimedTraversalConfig, TraversalOutcome, TraversalPhase,
            TraversalStatus,
        },
    },
    external_control_workload::{initial, run, signal},
    reactive_circular_path_workload::{LIMITS, axes},
    reactive_geometric_path_workload::source,
};
use std::time::Duration;

pub const PARTS: [&str; 6] = [
    "reactive",
    "transition",
    "returning",
    "settling",
    "dwell",
    "resume",
];

/**
 * Use the same geometry and motion envelope as the timed worker benchmark.
 */
fn config() -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_millis(180),
        max_advance_velocity: 1.,
        max_retract_velocity: 0.75,
        return_velocity: 1.,
        periodic: Some(PeriodicRetractionConfig {
            destination: RetractionDestination::Origin,
            infeasible: InfeasibleRetractionPolicy::Fault,
            interval: Duration::from_millis(60),
            dwell: Duration::from_millis(20),
            return_velocity: 1.,
        }),
    }
}

/**
 * Measure the actual period charge and deadline comparison.
 */
pub fn timer_tick(mut elapsed: Duration) -> (Duration, bool) {
    let due = config().periodic.unwrap().due(&mut elapsed, LIMITS.cycle);
    (elapsed, due)
}

/**
 * Resolve the exchange indices outside timing. Mirror the worker order:
 * exchange the previous command, settle against feedback, then prepare.
 * Select one representative tick for each phase and require two resumes.
 */
pub fn phases() -> ([usize; 6], usize) {
    let mut sample = initial();
    let mut status = TraversalStatus::default();
    let mut traversal = source(10, &axes(), &sample)
        .with_timed_traversal(config(), &mut status)
        .unwrap();
    let mut targets = [0; 6];
    let mut resumes = 0;
    for tick in 1..=1000 {
        for (drive, point) in sample.feedback[..3].iter_mut().zip(&sample.command) {
            drive.position = point.position;
            drive.velocity = point.velocity;
        }
        sample.inputs = signal(tick as u64, 1.);
        let before = traversal.traversal_status().phase;
        traversal.settle(&sample, 3, LIMITS.cycle.as_secs_f64());
        if tick == 1 {
            traversal.apply(Action::Start(()), &sample);
        }
        traversal.prepare(&mut sample, 3, LIMITS.cycle);
        let after = traversal.traversal_status();
        if tick == 25 {
            assert_eq!(after.phase, TraversalPhase::Reactive);
            targets[0] = tick;
        }
        if before == TraversalPhase::Reactive
            && after.phase == TraversalPhase::PeriodicReturning
            && targets[1] == 0
        {
            targets[1] = tick;
        }
        if before == TraversalPhase::PeriodicReturning
            && after.phase == TraversalPhase::PeriodicReturning
            && targets[2] == 0
            && sample.command[0].velocity < -0.999999
            && sample.command[1].position == 0.
        {
            targets[2] = tick;
        }
        if before == TraversalPhase::Settling && targets[3] == 0 {
            targets[3] = tick;
        }
        if before == TraversalPhase::Dwell
            && after.phase == TraversalPhase::Dwell
            && targets[4] == 0
        {
            targets[4] = tick;
        }
        if before == TraversalPhase::Dwell && after.phase == TraversalPhase::Reactive {
            if targets[5] == 0 {
                targets[5] = tick;
            }
            resumes += 1;
            assert_eq!(after.periodic_elapsed, LIMITS.cycle);
            assert_eq!(after.dwell_elapsed, Duration::ZERO);
        }
        if after.phase == TraversalPhase::Completed {
            assert_eq!(after.outcome, Some(TraversalOutcome::TimedOut));
            assert_eq!(after.elapsed, config().max_duration);
            assert!(resumes >= 2, "expected repeated periodic returns");
            assert!(targets.iter().all(|&target| target >= 2), "{targets:?}");
            assert!(
                targets.windows(2).all(|pair| pair[0] < pair[1]),
                "{targets:?}"
            );
            return (targets, tick);
        }
    }
    panic!("periodic traversal did not finish");
}

/**
 * Run the actual worker through the terminal return and its exchange.
 * The mirrored bus and action channel are prepared before cyclic timing.
 */
pub fn trial(end: usize, scheduler: impl CycleScheduler, observe: impl FnMut(CycleTiming)) {
    let mut status = TraversalStatus::default();
    let traversal = source(10, &axes(), &initial())
        .with_timed_traversal(config(), &mut status)
        .unwrap();
    run::<true, _>(
        traversal,
        (),
        LIMITS.cycle,
        end + 2,
        |exchange| signal(exchange, 1.),
        scheduler,
        observe,
    );
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
}

/**
 * Check that the selected worker phases are distinct and ordered.
 */
#[test]
fn periodic_worker_windows() {
    let (targets, end) = phases();
    assert!(targets[5] < end);
}
