//! Exercise sequence lifecycle and settlement through the simulated cyclic worker.

use super::{INITIAL, geometric, run_with_inputs};
use crate::{
    Composite, Execution, ShutdownError,
    cycle::{
        Action,
        reactive::{
            Reactive,
            sequence::{ReactiveTraversalSequence, SequenceStatus},
            traversal::{TimedTraversalConfig, TraversalOutcome, TraversalPhase},
        },
    },
    external_control_workload::signal,
};
use std::time::Duration;

/**
 * Configure a distinct logical budget for each prepared path.
 */
fn configuration(duration: Duration) -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: duration,
        max_advance_velocity: 3.,
        max_retract_velocity: 2.,
        return_velocity: 2.,
        periodic: None,
    }
}

/**
 * Prepare independent copies of the mixed path outside the worker cycle.
 */
fn paths(
    sample: &crate::cycle::Sample,
    durations: &[Duration],
) -> Vec<(crate::cycle::reactive::ReactivePath, TimedTraversalConfig)> {
    durations
        .iter()
        .map(|&duration| (geometric::source(sample), configuration(duration)))
        .collect()
}

/**
 * Pause during reactive travel and during the programmed return. The
 * interrupted attempt must retain its timer and outcome after resumption.
 */
#[test]
fn sequence_pause_resume_preserves_reactive_and_return() {
    let mut status = SequenceStatus::default();
    let result = run_with_inputs(
        geometric::configuration(),
        1700,
        |sample| {
            ReactiveTraversalSequence::new(
                paths(sample, &[Duration::from_millis(1200)]),
                &mut status,
                |owned| owned.indices().eq([1, 2]),
            )
            .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(())),
                60 | 800 => Some(Action::Pause),
                400 | 1100 => Some(Action::Resume),
                1160 => Some(Action::Stop),
                _ => None,
            })
        },
        |exchange| signal(exchange, 1.),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.completed, 0);
    assert_eq!(status.active, Some(0));
    assert!(!status.items[0].completed);
    assert_eq!(status.items[0].attempts, 1);
    assert_eq!(status.items[0].attempt.phase, TraversalPhase::Returning);
    assert_eq!(
        status.items[0].attempt.outcome,
        Some(TraversalOutcome::TimedOut)
    );
    assert_eq!(status.items[0].attempt.elapsed, Duration::from_millis(1200));
    for (pause, resume) in [(60, 400), (800, 1100)] {
        let paused = result
            .reports
            .iter()
            .find(|report| {
                report.state == Execution::Paused && report.sample.cycles as usize >= pause
            })
            .unwrap();
        assert!(paused.sample.settled(3));
        assert!(
            result.commands[resume - 10..resume]
                .iter()
                .all(|command| command[..3] == paused.sample.command[..3])
        );
        assert!(
            result.commands[resume + 10..resume + 60]
                .iter()
                .any(|command| command[1].velocity != 0. || command[2].velocity != 0.)
        );
    }
}

/**
 * Stop or fault in either phase must not confirm or advance the active path.
 */
#[test]
fn sequence_stop_and_fault_do_not_advance() {
    for at in [80, 380] {
        for fault in [false, true] {
            let mut status = SequenceStatus::default();
            let result = run_with_inputs(
                geometric::configuration(),
                1000,
                |sample| {
                    ReactiveTraversalSequence::new(
                        paths(sample, &[Duration::from_millis(1200); 2]),
                        &mut status,
                        |_| true,
                    )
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
            assert_eq!(status.active, Some(0));
            assert_eq!(status.completed, 0);
            assert!(status.items.iter().all(|item| !item.completed));
            assert_eq!(status.items[0].attempts, 1);
            assert_eq!(status.items[1].attempts, 0);
            assert_eq!(
                status.items[0].attempt.phase,
                if at == 80 {
                    TraversalPhase::Reactive
                } else {
                    TraversalPhase::Returning
                }
            );
        }
    }
}

/**
 * Hold feedback away from home after the first return. The next path must
 * wait until the measured position is valid, then begin without another Start.
 */
#[test]
fn sequence_waits_for_home_feedback() {
    let mut status = SequenceStatus::default();
    let mut moved = false;
    let mut held = 0;
    let result = run_with_inputs(
        geometric::configuration(),
        5000,
        |sample| {
            ReactiveTraversalSequence::new(
                paths(sample, &[Duration::from_millis(1200); 2]),
                &mut status,
                |_| true,
            )
            .unwrap()
        },
        move |tick, commands, feedback| {
            if commands[2].position != INITIAL[2] || commands[1].position != INITIAL[1] {
                moved = true;
            } else if moved && held < 8 {
                feedback[2].position += 0.01;
                held += 1;
                if held == 8 {
                    moved = false;
                }
            }
            Ok((tick == 1).then_some(Action::Start(())))
        },
        |exchange| signal(exchange, 1.),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.completed, 0);
    assert!(status.items[0].attempts >= 2);
    assert!(status.items[1].attempts >= 2);
    let departed = result
        .commands
        .iter()
        .position(|command| command[1].position != INITIAL[1] || command[2].position != INITIAL[2])
        .unwrap();
    let home = result.commands[departed..]
        .iter()
        .position(|command| {
            command[1].position == INITIAL[1]
                && command[2].position == INITIAL[2]
                && command[1].velocity == 0.
                && command[2].velocity == 0.
        })
        .unwrap()
        + departed;
    let next = result.commands[home..]
        .iter()
        .position(|command| command[1].position != INITIAL[1] || command[2].position != INITIAL[2])
        .unwrap()
        + home;
    assert!(
        next - home >= 8,
        "feedback must settle before the next departure"
    );
}

/**
 * A persistent home feedback error faults after the existing settling
 * timeout, without confirming the attempt or starting the next one.
 */
#[test]
fn sequence_home_feedback_timeout() {
    let mut status = SequenceStatus::default();
    let mut moved = false;
    let result = run_with_inputs(
        geometric::configuration(),
        3000,
        |sample| {
            ReactiveTraversalSequence::new(
                paths(sample, &[Duration::from_millis(1200); 2]),
                &mut status,
                |_| true,
            )
            .unwrap()
        },
        move |tick, commands, feedback| {
            if commands[1].position != INITIAL[1] || commands[2].position != INITIAL[2] {
                moved = true;
            } else if moved {
                feedback[2].position += 0.01;
            }
            Ok((tick == 1).then_some(Action::Start(())))
        },
        |exchange| signal(exchange, 1.),
    );
    assert_eq!(result.outcome, Err(ShutdownError::Motion("SETTLE_TIMEOUT")));
    assert_eq!(status.completed, 0);
    assert_eq!(status.active, Some(0));
    assert_eq!(status.items[1].attempts, 0);
    assert!(!status.items[0].completed);
}

/**
 * An independent axis retains its own target through sequence lifecycle
 * changes and continues moving after the sequence has finished.
 */
#[test]
fn sequence_composes_with_independent_axis() {
    for fault in [false, true] {
        let mut status = SequenceStatus::default();
        let result = run_with_inputs(
            geometric::configuration(),
            9000,
            |sample| {
                let sequence = ReactiveTraversalSequence::new(
                    paths(sample, &[Duration::from_secs(30); 2]),
                    &mut status,
                    |owned| owned.indices().eq([1, 2]),
                )
                .unwrap();
                let independent = Reactive::new(0, 3, geometric::configuration(), sample).unwrap();
                Composite::new(sequence, independent, &sample.command[..3], |_, _| true).unwrap()
            },
            move |tick, _, _| {
                Ok(match tick {
                    1 => Some(Action::Start((Some(()), Some(1.)))),
                    60 => Some(Action::Pause),
                    400 => Some(Action::Resume),
                    8500 if !fault => Some(Action::Stop),
                    _ => None,
                })
            },
            move |exchange| {
                signal(
                    exchange,
                    if fault && exchange == 800 {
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
            assert!(result.reports.last().unwrap().sample.settled(3));
            assert_eq!(status.completed, 0);
        } else {
            assert_eq!(result.outcome, Ok(()));
            assert_eq!(status.completed, 2);
            assert!(status.items.iter().all(|item| item.completed));
            assert_eq!(result.reports.last().unwrap().state, Execution::Stopped);
            assert!(result.commands[8000..].iter().any(|command| {
                command[0].velocity > 0.
                    && command[1].position == INITIAL[1]
                    && command[2].position == INITIAL[2]
            }));
        }
        let paused = result
            .reports
            .iter()
            .find(|report| report.state == Execution::Paused)
            .unwrap();
        assert!(paused.sample.settled(3));
        assert!(result.commands[450..500].iter().any(|command| {
            command[0].velocity > 0. && (command[1].velocity != 0. || command[2].velocity != 0.)
        }));
    }
}
