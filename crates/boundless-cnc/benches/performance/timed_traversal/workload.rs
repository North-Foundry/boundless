//! Single-use timed XY traversal on the existing mirrored process bus.

use crate::{
    CycleScheduler, CycleTiming,
    cycle::{
        Action, MotionExecution,
        reactive::traversal::{
            TimedTraversalConfig, TraversalOutcome, TraversalPhase, TraversalStatus, charge,
        },
    },
    external_control_workload::{initial, run, signal},
    reactive_circular_path_workload::{LIMITS, axes},
    reactive_geometric_path_workload::source,
};
use std::time::Duration;

pub const WINDOW: usize = 520;

/**
 * Time out inside the arc or allow the last line to finish.
 */
fn config(timeout: bool) -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_millis(if timeout { 85 } else { 1000 }),
        max_advance_velocity: 1.,
        max_retract_velocity: 0.75,
        return_velocity: 1.,
        periodic: None,
    }
}

/**
 * Measure the integer period update independently of geometry.
 */
pub fn timer_tick(elapsed: Duration) -> Duration {
    charge(elapsed, LIMITS.cycle)
}

/**
 * Resolve exact preparation ticks outside timed trials. Both traces visit
 * the first line at cruise while advancing and while returning.
 */
pub fn phases(timeout: bool) -> [usize; 4] {
    let mut sample = initial();
    let mut status = TraversalStatus::default();
    let mut traversal = source(10, &axes(), &sample)
        .with_timed_traversal(config(timeout), &mut status)
        .unwrap();
    traversal.apply(Action::Start(()), &sample);
    let mut transition = 0;
    let mut returning = 0;
    for tick in 1..=WINDOW {
        sample.inputs = signal(tick as u64, 1.);
        traversal.prepare(&mut sample, 3, LIMITS.cycle);
        let current = traversal.traversal_status();
        if tick == 25 {
            assert_eq!(current.phase, TraversalPhase::Reactive);
            assert!((sample.command[0].velocity - 1.).abs() < 1e-10);
        }
        if current.phase == TraversalPhase::Returning {
            if transition == 0 {
                transition = tick;
            }
            if sample.command[1].position == 0. && sample.command[0].velocity < -0.999999 {
                returning = tick;
            }
        }
        if current.phase == TraversalPhase::Completed {
            assert!(transition > 25 && returning > transition);
            assert_eq!(current.elapsed, LIMITS.cycle * transition as u32);
            assert_eq!(
                current.outcome,
                Some(if timeout {
                    TraversalOutcome::TimedOut
                } else {
                    TraversalOutcome::ReachedEnd
                })
            );
            return [25, transition, returning, tick];
        }
    }
    panic!("timed traversal did not return");
}

/**
 * Run one fresh worker to a fixed horizon. The benchmark selects the
 * active interval from preflight and excludes idle ticks after completion.
 */
pub fn trial(timeout: bool, scheduler: impl CycleScheduler, observe: impl FnMut(CycleTiming)) {
    let mut status = TraversalStatus::default();
    let traversal = source(10, &axes(), &initial())
        .with_timed_traversal(config(timeout), &mut status)
        .unwrap();
    run::<true, _>(
        traversal,
        (),
        LIMITS.cycle,
        WINDOW,
        |exchange| signal(exchange, 1.),
        scheduler,
        observe,
    );
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(
        status.outcome,
        Some(if timeout {
            TraversalOutcome::TimedOut
        } else {
            TraversalOutcome::ReachedEnd
        })
    );
}

/**
 * Ensure that the sampled ticks capture distinct transitions in both runs.
 */
#[test]
fn timed_worker_windows() {
    let timeout = phases(true);
    let end = phases(false);
    assert_eq!(timeout[1], 85);
    assert!(end[1] > timeout[1]);
    assert!(end[3] > timeout[3]);
}
