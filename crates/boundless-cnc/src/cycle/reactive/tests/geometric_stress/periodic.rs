//! Exercise periodic returns and dwell through the simulated cyclic worker.

use super::{INITIAL, TICKS, limits, plane, verify};
use crate::{
    Composite, Execution, Setpoint, ShutdownError,
    cycle::{
        Action,
        reactive::{
            Reactive,
            sequence::{ReactiveTraversalSequence, SequenceStatus},
            traversal::{
                InfeasibleRetractionPolicy, PeriodicRetractionConfig, RetractionDestination,
                TimedTraversalConfig, TraversalOutcome, TraversalPhase, TraversalStatus,
            },
        },
    },
    external_control_workload::signal,
};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};

/**
 * Use off-grid durations to exercise rounding to whole worker periods.
 */
fn config(interval_micros: u64, duration_millis: u64) -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_millis(duration_millis),
        max_advance_velocity: 2.,
        max_retract_velocity: 1.8,
        return_velocity: 1.7,
        periodic: Some(PeriodicRetractionConfig {
            destination: RetractionDestination::Origin,
            infeasible: InfeasibleRetractionPolicy::Fault,
            interval: Duration::from_micros(interval_micros),
            dwell: Duration::from_micros(43_500),
            return_velocity: 1.6,
        }),
    }
}

/**
 * Vary the external direction while leaving programmed returns authoritative.
 */
fn demand(exchange: u64, run: usize) -> f64 {
    if !run.is_multiple_of(2) {
        return 0.9 + (exchange % 11) as f64 * 0.005;
    }
    match (exchange / 37 + run as u64) % 7 {
        0 => -0.65,
        1 => 0.,
        _ => 0.85 + (exchange % 11) as f64 * 0.01,
    }
}

/**
 * Count distinct departures and returns to the common origin, checking that
 * every observed return has a stationary dwell before the next departure.
 */
fn check_returns(commands: &[[Setpoint; 3]], run: usize, check_dwell: bool) -> usize {
    let (slots, _) = plane(run);
    let mut departed = false;
    let mut returning = false;
    let mut home_ticks = 0;
    let mut returns = 0;
    for batch in commands {
        let home = slots.iter().all(|&axis| {
            (batch[axis].position - INITIAL[axis]).abs() < 1e-12 && batch[axis].velocity == 0.
        });
        if !home {
            departed = true;
            if home_ticks != 0 && returning {
                if check_dwell {
                    assert!(home_ticks >= 44, "dwell ended after {home_ticks} exchanges");
                }
                returning = false;
            }
            home_ticks = 0;
        } else if departed && returning {
            home_ticks += 1;
            if home_ticks == 1 {
                returns += 1;
            }
        }
        // The first mixed element departs along the positive first coordinate.
        if departed && batch[slots[0]].velocity < -0.01 {
            returning = true;
        }
    }
    returns
}

/**
 * Run one timed source through repeated periodic cycles, including a pause
 * during the run. The bus guards allocation, reallocation and deallocation.
 */
fn periodic_run(run: usize) -> usize {
    let mut status = TraversalStatus::default();
    let status_ref = &mut status;
    let (interval, duration) = if run.is_multiple_of(2) {
        (180_500, 1_500)
    } else {
        (1_200_500, 4_500)
    };
    let result = super::super::run_with_inputs(
        limits(),
        TICKS,
        move |sample| {
            super::path(sample, run)
                .with_timed_traversal(config(interval, duration), status_ref)
                .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(())),
                150 => Some(Action::Pause),
                750 => Some(Action::Resume),
                _ => None,
            })
        },
        move |exchange| signal(exchange, demand(exchange, run)),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
    assert_eq!(status.elapsed, Duration::from_millis(duration));
    assert!(check_returns(&result.commands, run, !run.is_multiple_of(2)) >= 2);
    if !run.is_multiple_of(2) {
        let (slots, _) = plane(run);
        assert!(
            result
                .commands
                .iter()
                .any(|batch| (batch[slots[1]].position - INITIAL[slots[1]]).abs() > 0.0001),
            "did not enter the arc"
        );
    }
    verify(&result.commands, run, false);
    result
        .reports
        .iter()
        .find(|r| r.state == Execution::Completed)
        .unwrap()
        .sample
        .cycles as usize
}

/**
 * Keep periodic returns within the active attempt while the independent
 * peer runs. Both entries time out and retry without marking completion.
 */
fn composite_sequence() -> usize {
    let (slots, peer) = plane(0);
    let reference = super::super::run_execution(
        limits(),
        13_000,
        move |sample| Reactive::new(peer, 3, limits(), sample).unwrap(),
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(0.7)),
                150 => Some(Action::Pause),
                750 => Some(Action::Resume),
                12_000 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(reference.outcome, Ok(()));
    let mut status = SequenceStatus::default();
    let result = super::super::run_with_inputs(
        limits(),
        13_000,
        |sample| {
            let paths = (0..2)
                .map(|_| (super::path(sample, 0), config(80_500, 400)))
                .collect();
            let sequence = ReactiveTraversalSequence::new(paths, &mut status, |owned| {
                owned.owns(slots[0]) && owned.owns(slots[1]) && !owned.owns(peer)
            })
            .unwrap();
            let other = Reactive::new(peer, 3, limits(), sample).unwrap();
            Composite::new(sequence, other, &sample.command[..3], |a, b| {
                slots.into_iter().all(|slot| a.owns(slot)) && b.indices().eq([peer])
            })
            .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((Some(()), Some(0.7)))),
                150 => Some(Action::Pause),
                750 => Some(Action::Resume),
                12_000 => Some(Action::Stop),
                _ => None,
            })
        },
        |exchange| signal(exchange, 0.9),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.completed, 0);
    assert!(
        status
            .items
            .iter()
            .all(|item| !item.completed && item.attempts >= 2),
        "{status:?}"
    );
    assert!(check_returns(&result.commands, 0, false) >= 4);
    assert_eq!(result.commands.len(), reference.commands.len());
    for (actual, expected) in result.commands.iter().zip(&reference.commands) {
        assert_eq!(actual[peer], expected[peer]);
    }
    verify(&result.commands, 0, false);
    12_000
}

/**
 * Interrupt a programmed return or a settled dwell. Faults use the process
 * input channel and remain latched even after the signal becomes valid.
 */
fn interrupted(dwell: bool, fault: bool) {
    let invalid = Arc::new(AtomicBool::new(false));
    let control_invalid = Arc::clone(&invalid);
    let mut status = TraversalStatus::default();
    let status_ref = &mut status;
    let (slots, _) = plane(0);
    let mut returning = false;
    let mut home_ticks = 0;
    let mut triggered = false;
    let result = super::super::run_with_inputs(
        limits(),
        1_500,
        move |sample| {
            super::path(sample, 0)
                .with_timed_traversal(config(180_500, 1_000), status_ref)
                .unwrap()
        },
        move |tick, batch, _| {
            if tick == 1 {
                return Ok(Some(Action::Start(())));
            }
            if batch[slots[0]].velocity < -0.01 {
                returning = true;
            }
            if returning
                && slots.iter().all(|&axis| {
                    (batch[axis].position - INITIAL[axis]).abs() < 1e-12
                        && batch[axis].velocity == 0.
                })
            {
                home_ticks += 1;
            }
            if !triggered && returning && (!dwell || home_ticks >= 8) {
                triggered = true;
                if fault {
                    control_invalid.store(true, Ordering::Relaxed);
                } else {
                    return Ok(Some(Action::Stop));
                }
            }
            Ok(None)
        },
        move |exchange| {
            signal(
                exchange,
                if invalid.load(Ordering::Relaxed) {
                    f64::NAN
                } else {
                    0.9
                },
            )
        },
    );
    if fault {
        assert_eq!(result.outcome, Err(ShutdownError::Motion("INVALID_INPUT")));
        assert_eq!(result.reports.last().unwrap().state, Execution::Faulted);
    } else {
        assert_eq!(result.outcome, Ok(()));
        assert_eq!(result.reports.last().unwrap().state, Execution::Stopped);
    }
    assert_eq!(status.outcome, None);
    assert!(status.elapsed < Duration::from_secs(1));
    verify(&result.commands, 0, false);
}

/**
 * Pause during return or dwell, then resume the same attempt. Braking may
 * reach home while paused; the reactive budget must still exclude the pause.
 */
fn pause_phase(dwell: bool) {
    let (slots, _) = plane(0);
    let mut returning = false;
    let mut home_ticks = 0;
    let mut paused_at = None;
    let mut status = TraversalStatus::default();
    let status_ref = &mut status;
    let result = super::super::run_with_inputs(
        limits(),
        16_000,
        move |sample| {
            super::path(sample, 0)
                .with_timed_traversal(config(180_500, 800), status_ref)
                .unwrap()
        },
        move |tick, batch, _| {
            if tick == 1 {
                return Ok(Some(Action::Start(())));
            }
            if batch[slots[0]].velocity < -0.01 {
                returning = true;
            }
            if returning
                && slots.iter().all(|&axis| {
                    (batch[axis].position - INITIAL[axis]).abs() < 1e-12
                        && batch[axis].velocity == 0.
                })
            {
                home_ticks += 1;
            }
            if paused_at.is_none() && returning && (!dwell || home_ticks >= 8) {
                paused_at = Some(tick);
                return Ok(Some(Action::Pause));
            }
            if paused_at.is_some_and(|start| tick == start + 600) {
                return Ok(Some(Action::Resume));
            }
            Ok(None)
        },
        |exchange| signal(exchange, 0.9),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
    assert_eq!(status.elapsed, Duration::from_millis(800));
    let mut states = result.reports.iter().map(|report| report.state);
    for expected in [
        Execution::Pausing,
        Execution::Paused,
        Execution::Running,
        Execution::Completed,
    ] {
        if dwell && expected == Execution::Pausing {
            continue;
        }
        assert!(
            states.any(|state| state == expected),
            "missing {expected:?}"
        );
    }
    verify(&result.commands, 0, false);
}

/**
 * Check repeated returns, sequence ownership, composition and interruptions.
 */
#[test]
fn periodic_mixed_worker_smoke() {
    periodic_run(0);
    periodic_run(1);
    composite_sequence();
    for dwell in [false, true] {
        pause_phase(dwell);
        for fault in [false, true] {
            interrupted(dwell, fault);
        }
    }
}

/**
 * Count actual worker exchanges across mixed geometries and sequence runs.
 */
#[test]
#[ignore = "release stress"]
fn million_periodic_worker_exchanges() {
    let mut exchanges = 0;
    for run in 0..256 {
        exchanges += periodic_run(run);
        if run.is_multiple_of(8) {
            exchanges += composite_sequence();
        }
        if exchanges >= 1_000_000 {
            break;
        }
    }
    for dwell in [false, true] {
        pause_phase(dwell);
        for fault in [false, true] {
            interrupted(dwell, fault);
        }
    }
    assert!(exchanges >= 1_000_000, "{exchanges} exchanges");
}
