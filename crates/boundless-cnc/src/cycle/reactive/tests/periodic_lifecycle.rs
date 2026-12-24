//! Periodic return, feedback settlement and dwell through the cyclic worker.

use super::{INITIAL, geometric, run_with_inputs};
use crate::{
    Composite, Execution, ShutdownError,
    cycle::{
        Action,
        reactive::{
            Reactive,
            traversal::{
                InfeasibleRetractionPolicy, PeriodicRetractionConfig, RetractionDestination,
                TimedTraversalConfig, TraversalPhase, TraversalStatus,
            },
        },
    },
    external_control_workload::signal,
};
use std::{
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    time::Duration,
};

/**
 * Use a period that leaves enough time to move before the first retraction.
 */
fn configuration() -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_millis(1200),
        max_advance_velocity: 3.,
        max_retract_velocity: 2.,
        return_velocity: 2.,
        periodic: Some(PeriodicRetractionConfig {
            destination: RetractionDestination::Origin,
            infeasible: InfeasibleRetractionPolicy::Fault,
            interval: Duration::from_millis(400),
            dwell: Duration::from_millis(200),
            return_velocity: 2.,
        }),
    }
}

/**
 * Recognize the first stationary origin command after leaving home.
 */
fn home(command: &[crate::Setpoint]) -> bool {
    command[1].position == INITIAL[1]
        && command[2].position == INITIAL[2]
        && command[1].velocity == 0.
        && command[2].velocity == 0.
}

/**
 * Feedback from before the home reference must not start the dwell. Hold
 * feedback off home for twelve exchanges, then allow confirmation and check
 * the subsequent stationary dwell before the next departure.
 */
#[test]
fn periodic_waits_for_exchanged_home_feedback() {
    let mut status = TraversalStatus::default();
    let mut moved = false;
    let mut held = 0;
    let result = run_with_inputs(
        geometric::configuration(),
        5000,
        |sample| {
            geometric::source(sample)
                .with_timed_traversal(configuration(), &mut status)
                .unwrap()
        },
        move |tick, command, feedback| {
            if !home(command) {
                moved = true;
            } else if moved && held < 12 {
                feedback[2].position += 0.01;
                held += 1;
                if held == 12 {
                    moved = false;
                }
            }
            Ok((tick == 1).then_some(Action::Start(())))
        },
        |exchange| signal(exchange, 1.),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(status.elapsed, configuration().max_duration);
    let departed = result.commands.iter().position(|c| !home(c)).unwrap();
    let first_home = result.commands[departed..]
        .iter()
        .position(|c| home(c))
        .unwrap()
        + departed;
    let next = result.commands[first_home..]
        .iter()
        .position(|c| !home(c))
        .unwrap()
        + first_home;
    let dwell_ticks = configuration().periodic.unwrap().dwell.as_millis()
        / geometric::configuration().cycle.as_millis();
    assert_eq!(next - first_home, 12 + dwell_ticks as usize + 1);
}

/**
 * Persistent feedback error at the first periodic home must fault instead
 * of resuming external motion.
 */
#[test]
fn periodic_home_feedback_timeout() {
    let mut status = TraversalStatus::default();
    let mut moved = false;
    let result = run_with_inputs(
        geometric::configuration(),
        3000,
        |sample| {
            geometric::source(sample)
                .with_timed_traversal(configuration(), &mut status)
                .unwrap()
        },
        move |tick, command, feedback| {
            if !home(command) {
                moved = true;
            } else if moved {
                feedback[2].position += 0.01;
            }
            Ok((tick == 1).then_some(Action::Start(())))
        },
        |exchange| signal(exchange, 1.),
    );
    assert_eq!(result.outcome, Err(ShutdownError::Motion("SETTLE_TIMEOUT")));
    assert_eq!(status.phase, TraversalPhase::Settling);
    assert_eq!(status.dwell_elapsed, Duration::ZERO);
    assert_eq!(status.periodic_elapsed, Duration::from_millis(400));
}

/**
 * Interrupt return, settlement or dwell. Feedback is delayed at home so
 * settlement and dwell are separately observable at the bus boundary.
 */
#[test]
fn periodic_lifecycle_interruptions() {
    for phase in [
        TraversalPhase::PeriodicReturning,
        TraversalPhase::Settling,
        TraversalPhase::Dwell,
    ] {
        for interruption in 0..3 {
            let fault_exchange = Arc::new(AtomicU64::new(u64::MAX));
            let input_fault = Arc::clone(&fault_exchange);
            let mut status = TraversalStatus::default();
            let mut moved = false;
            let mut home_tick = None;
            let mut triggered = false;
            let mut resume_at = None;
            let result = run_with_inputs(
                geometric::configuration(),
                5000,
                |sample| {
                    geometric::source(sample)
                        .with_timed_traversal(configuration(), &mut status)
                        .unwrap()
                },
                move |tick, command, feedback| {
                    if !home(command) {
                        moved = true;
                    } else if moved && home_tick.is_none() {
                        home_tick = Some(tick);
                    }
                    if home_tick.is_some_and(|t| tick < t + 12) {
                        feedback[2].position += 0.01;
                    }
                    if tick == 1 {
                        return Ok(Some(Action::Start(())));
                    }
                    if !triggered {
                        let ready = match phase {
                            TraversalPhase::PeriodicReturning => tick == 105,
                            TraversalPhase::Settling => home_tick.is_some_and(|t| tick == t + 2),
                            TraversalPhase::Dwell => home_tick.is_some_and(|t| tick == t + 16),
                            _ => unreachable!(),
                        };
                        if ready {
                            triggered = true;
                            return Ok(match interruption {
                                0 => {
                                    resume_at = Some(tick + 500);
                                    Some(Action::Pause)
                                }
                                1 => Some(Action::Stop),
                                _ => {
                                    // The input image is consumed on the next evaluation.
                                    fault_exchange.store(tick as u64, Ordering::Relaxed);
                                    None
                                }
                            });
                        }
                    }
                    if resume_at == Some(tick) {
                        return Ok(Some(Action::Resume));
                    }
                    Ok(None)
                },
                move |exchange| {
                    signal(
                        exchange,
                        if exchange == input_fault.load(Ordering::Relaxed) {
                            f64::NAN
                        } else {
                            1.
                        },
                    )
                },
            );
            match interruption {
                0 => {
                    assert_eq!(result.outcome, Ok(()), "{phase:?}");
                    assert!(
                        result.reports.iter().any(|r| r.state == Execution::Paused),
                        "{phase:?}"
                    );
                    assert_eq!(
                        status.phase,
                        TraversalPhase::Completed,
                        "{phase:?}: {status:?}, last state {:?}",
                        result.reports.last().unwrap().state
                    );
                    assert_eq!(status.elapsed, configuration().max_duration);
                }
                1 => {
                    assert_eq!(result.outcome, Ok(()), "{phase:?}");
                    assert_eq!(result.reports.last().unwrap().state, Execution::Stopped);
                    assert_eq!(status.phase, phase);
                    assert_eq!(status.outcome, None);
                }
                _ => {
                    assert_eq!(
                        result.outcome,
                        Err(ShutdownError::Motion("INVALID_INPUT")),
                        "{phase:?}"
                    );
                    assert_eq!(result.reports.last().unwrap().state, Execution::Faulted);
                    assert_eq!(status.phase, phase);
                    assert_eq!(status.outcome, None);
                }
            }
        }
    }
}

/**
 * A separately owned moving axis must not prevent periodic home confirmation
 * or dwell, and it continues moving during the path's hold.
 */
#[test]
fn periodic_dwell_with_independent_moving_peer() {
    let mut status = TraversalStatus::default();
    let result = run_with_inputs(
        geometric::configuration(),
        5000,
        |sample| {
            let xy = geometric::source(sample)
                .with_timed_traversal(configuration(), &mut status)
                .unwrap();
            let z = Reactive::new(0, 3, geometric::configuration(), sample).unwrap();
            Composite::new(xy, z, &sample.command[..3], |_, _| true).unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((Some(()), Some(1.)))),
                4500 => Some(Action::Stop),
                _ => None,
            })
        },
        |exchange| signal(exchange, 1.),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(status.elapsed, configuration().max_duration);
    let departed = result.commands.iter().position(|c| !home(c)).unwrap();
    let first_home = result.commands[departed..]
        .iter()
        .position(|c| home(c))
        .unwrap()
        + departed;
    assert!(
        result.commands[first_home..first_home + 30]
            .iter()
            .all(|c| home(c) && c[0].velocity > 0.)
    );
}

/**
 * A stale image on the very first possible resume must fault before the
 * temporary counters reset. A queued stop at the same boundary also holds.
 */
#[test]
fn periodic_resume_cannot_override_stale_input_or_stop() {
    let period = geometric::configuration().cycle;
    for stop in [false, true] {
        let mut settings = configuration();
        let policy = settings.periodic.as_mut().unwrap();
        policy.interval = period;
        policy.dwell = period * 2;
        let mut status = TraversalStatus::default();
        let run = run_with_inputs(
            geometric::configuration(),
            20,
            |sample| {
                geometric::source(sample)
                    .with_timed_traversal(settings, &mut status)
                    .unwrap()
            },
            move |tick, _, _| {
                Ok(match tick {
                    1 => Some(Action::Start(())),
                    4 if stop => Some(Action::Stop),
                    8 => Some(Action::Resume),
                    _ => None,
                })
            },
            move |tick| match tick {
                1 => signal(1, 0.),
                4 if !stop => signal(3, 1.),
                _ => signal(tick, 1.),
            },
        );
        if stop {
            assert_eq!(run.outcome, Ok(()));
            assert_eq!(run.reports.last().unwrap().state, Execution::Stopped);
        } else {
            assert_eq!(run.outcome, Err(ShutdownError::Motion("INVALID_INPUT")));
        }
        assert!(run.commands.iter().all(|batch| home(batch)));
        assert_eq!(status.phase, TraversalPhase::Dwell);
        assert_eq!(status.elapsed, period);
        assert_eq!(status.periodic_elapsed, period);
        assert_eq!(status.dwell_elapsed, period * 2);
        assert_eq!(status.outcome, None);
    }
}
