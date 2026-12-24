//! Timed path lifecycle and axis composition through the real cyclic worker.

use super::{INITIAL, geometric, run_with_inputs};
use crate::{
    Composite, Execution, ShutdownError,
    cycle::{
        Action,
        reactive::{
            Reactive,
            traversal::{TimedTraversalConfig, TraversalOutcome, TraversalPhase, TraversalStatus},
        },
    },
    external_control_workload::signal,
};
use std::time::Duration;

/**
 * Use the same period and machine ordering as the mixed path fixture.
 */
fn configuration() -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_millis(1200),
        max_advance_velocity: 3.,
        max_retract_velocity: 2.,
        return_velocity: 2.,
        periodic: None,
    }
}

/**
 * Pause during both phases, then check held commands and resumed motion.
 */
#[test]
fn pause_resume_preserves_both_phases() {
    let mut status = TraversalStatus::default();
    let result = run_with_inputs(
        geometric::configuration(),
        3200,
        |sample| {
            geometric::source(sample)
                .with_timed_traversal(configuration(), &mut status)
                .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(())),
                60 | 800 => Some(Action::Pause),
                400 | 1100 => Some(Action::Resume),
                _ => None,
            })
        },
        |exchange| signal(exchange, 1.),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
    assert_eq!(status.elapsed, configuration().max_duration);
    for (pause, resume) in [(60, 400), (800, 1100)] {
        let paused = result
            .reports
            .iter()
            .find(|r| r.state == Execution::Paused && (r.sample.cycles as usize) >= pause)
            .unwrap();
        assert!(paused.sample.settled(3));
        let held = paused.sample.command;
        assert!(
            result.commands[resume - 10..resume]
                .iter()
                .all(|c| c[..3] == held[..3])
        );
        assert!(
            result.commands[resume + 10..resume + 60]
                .iter()
                .any(|c| c[1].velocity != 0. || c[2].velocity != 0.)
        );
    }
    let final_command = result.commands.last().unwrap();
    assert_eq!(
        [
            final_command[0].position,
            final_command[1].position,
            final_command[2].position
        ],
        INITIAL
    );
    assert!(final_command.iter().all(|c| c.velocity == 0.));
}

/**
 * Stopping after a pause exposes the exact charged running time, excluding
 * both the braking ticks and the stationary hold.
 */
#[test]
fn timer_excludes_pause_braking_and_hold() {
    let mut status = TraversalStatus::default();
    let result = run_with_inputs(
        geometric::configuration(),
        900,
        |sample| {
            geometric::source(sample)
                .with_timed_traversal(configuration(), &mut status)
                .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(())),
                60 => Some(Action::Pause),
                400 => Some(Action::Resume),
                460 => Some(Action::Stop),
                _ => None,
            })
        },
        |exchange| signal(exchange, if exchange >= 400 { -1. } else { 1. }),
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(result.commands[400][2].velocity < 0.);
    assert_eq!(result.reports.last().unwrap().state, Execution::Stopped);
    assert_eq!(status.phase, TraversalPhase::Reactive);
    assert_eq!(status.outcome, None);
    assert_eq!(status.elapsed, geometric::configuration().cycle * (59 + 60));
}

/**
 * Stop and invalid process samples must brake without advancing the phase
 * or initiating another return, in either phase.
 */
#[test]
fn stop_and_fault_freeze_each_phase() {
    for (at, phase, outcome, elapsed) in [
        (
            80,
            TraversalPhase::Reactive,
            None,
            geometric::configuration().cycle * 79,
        ),
        (
            380,
            TraversalPhase::Returning,
            Some(TraversalOutcome::TimedOut),
            configuration().max_duration,
        ),
    ] {
        for fault in [false, true] {
            let mut status = TraversalStatus::default();
            let result = run_with_inputs(
                geometric::configuration(),
                1000,
                |sample| {
                    geometric::source(sample)
                        .with_timed_traversal(configuration(), &mut status)
                        .unwrap()
                },
                move |tick, _, _| {
                    Ok(if tick == 1 {
                        Some(Action::Start(()))
                    } else if tick == at && !fault {
                        Some(Action::Stop)
                    } else {
                        None
                    })
                },
                move |exchange| {
                    signal(
                        exchange,
                        if fault && exchange == at as u64 {
                            f64::NAN
                        } else {
                            1.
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
            assert!(result.reports.last().unwrap().sample.settled(3));
            assert_eq!(status.phase, phase);
            assert_eq!(status.outcome, outcome);
            assert_eq!(status.elapsed, elapsed);
        }
    }
}

/**
 * A feedback timeout during fault braking must retain the original input fault.
 */
#[test]
fn input_fault_survives_persistent_feedback_mismatch() {
    let mut status = TraversalStatus::default();
    let result = run_with_inputs(
        geometric::configuration(),
        4000,
        |sample| {
            geometric::source(sample)
                .with_timed_traversal(configuration(), &mut status)
                .unwrap()
        },
        |tick, _, feedback| {
            if tick >= 80 {
                feedback[2].position += 0.01;
            }
            Ok((tick == 1).then_some(Action::Start(())))
        },
        |exchange| signal(exchange, if exchange == 80 { f64::NAN } else { 1. }),
    );
    assert_eq!(result.outcome, Err(ShutdownError::Motion("INVALID_INPUT")));
    assert_eq!(result.reports.last().unwrap().state, Execution::Faulted);
    assert!(!result.reports.last().unwrap().sample.settled(3));
}

/**
 * A timed XY path and an independent Z velocity source retain their slots
 * through coordinated pause, resume, stop and input faults.
 */
#[test]
fn composite_coordinates_lifecycle_and_holds_completed_xy() {
    for fault in [false, true] {
        let mut status = TraversalStatus::default();
        let result = run_with_inputs(
            geometric::configuration(),
            2200,
            |sample| {
                let xy = geometric::source(sample)
                    .with_timed_traversal(configuration(), &mut status)
                    .unwrap();
                let z = Reactive::new(0, 3, geometric::configuration(), sample).unwrap();
                Composite::new(xy, z, &sample.command[..3], |_, _| true).unwrap()
            },
            move |tick, _, _| {
                Ok(match tick {
                    1 => Some(Action::Start((Some(()), Some(1.)))),
                    60 => Some(Action::Pause),
                    400 => Some(Action::Resume),
                    1500 if !fault => Some(Action::Stop),
                    _ => None,
                })
            },
            move |exchange| {
                signal(
                    exchange,
                    if fault && exchange == 760 {
                        f64::NAN
                    } else {
                        1.
                    },
                )
            },
        );
        if fault {
            assert_eq!(result.outcome, Err(ShutdownError::Motion("INVALID_INPUT")));
            assert_eq!(status.phase, TraversalPhase::Returning);
        } else {
            assert_eq!(result.outcome, Ok(()));
            assert_eq!(result.reports.last().unwrap().state, Execution::Stopped);
        }
        let paused = result
            .reports
            .iter()
            .find(|r| r.state == Execution::Paused)
            .unwrap();
        assert!(paused.sample.settled(3));
        assert!(
            result.commands[450..500]
                .iter()
                .any(|c| c[0].velocity > 0. && (c[1].velocity != 0. || c[2].velocity != 0.))
        );
        assert!(result.reports.last().unwrap().sample.settled(3));
        if !fault {
            assert_eq!(status.phase, TraversalPhase::Completed);
            assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
            assert!(
                result.commands[1400..1450]
                    .iter()
                    .any(|c| c[0].velocity > 0.
                        && c[1].position == INITIAL[1]
                        && c[2].position == INITIAL[2])
            );
        }
    }
}
