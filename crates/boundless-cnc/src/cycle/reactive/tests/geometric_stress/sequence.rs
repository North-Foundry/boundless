//! Exercise round-robin traversal through the real worker and its heap guard.

use super::{EPS, INITIAL, Piece, geometry, limits, plane, verify};
use crate::{
    Axis, Composite, Execution, Setpoint, ShutdownError,
    cycle::{
        Action, Sample,
        reactive::{
            Reactive, ReactivePath,
            sequence::{ReactiveTraversalSequence, SequenceStatus},
            traversal::{TimedTraversalConfig, TraversalOutcome, TraversalPhase},
        },
    },
    external_control_workload::signal,
};
use boundless_runtime::{
    AxisKinematicLimit, AxisKinematicLimits, CircularArc, LinearPath, PathElement,
};
use std::{f64::consts::FRAC_PI_2, time::Duration};

/**
 * Rotate a vector by an exact quarter turn in the programmed plane.
 */
fn rotate([x, y]: [f64; 2], turns: usize) -> [f64; 2] {
    match turns % 4 {
        0 => [x, y],
        1 => [-y, x],
        2 => [-x, -y],
        _ => [y, -x],
    }
}

/**
 * Prepare a rotated copy of the mixed fixture about the common machine origin.
 * Different first directions make each attempt visible in the command trace.
 */
fn rotated_path(sample: &Sample, turns: usize) -> ReactivePath {
    let (slots, peer) = plane(0);
    let (space, _, pieces) = geometry(0);
    let origin = slots.map(|slot| INITIAL[slot]);
    let point = |p: [f64; 2]| {
        let delta = rotate([p[0] - origin[0], p[1] - origin[1]], turns);
        space
            .position([origin[0] + delta[0], origin[1] + delta[1]])
            .unwrap()
    };
    let elements = pieces.map(|piece| match piece {
        Piece::Line(a, b) => PathElement::Line(LinearPath::new(point(a), point(b)).unwrap()),
        Piece::Arc {
            center,
            radius,
            sweep,
        } => PathElement::Arc(
            CircularArc::new(
                point(center),
                [0, 1],
                radius,
                (turns % 4) as f64 * FRAC_PI_2,
                sweep,
            )
            .unwrap(),
        ),
    });
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let bound = AxisKinematicLimit::new(Some(2.), Some(20.), None, Some(200.)).unwrap();
    let bounds = AxisKinematicLimits::new(space, [bound; 2]).unwrap();
    ReactivePath::on_geometric_path(&axes, elements, &bounds, limits().cycle, sample, |owned| {
        owned.owns(slots[0]) && owned.owns(slots[1]) && !owned.owns(peer)
    })
    .unwrap()
}

/**
 * Prepare all paths and reserve the status before starting the worker.
 */
fn sequence<'a>(
    sample: &Sample,
    size: usize,
    status: &'a mut SequenceStatus,
) -> ReactiveTraversalSequence<'a> {
    let (slots, peer) = plane(0);
    let paths = (0..size)
        .map(|index| {
            let config = TimedTraversalConfig {
                channel: 0,
                max_duration: Duration::from_secs(if size > 1 && index < 2 { 3 } else { 12 }),
                max_advance_velocity: 2.,
                max_retract_velocity: 1.8,
                return_velocity: 1.8,
                periodic: None,
            };
            (rotated_path(sample, index), config)
        })
        .collect();
    ReactiveTraversalSequence::new(paths, status, |owned| {
        owned.owns(slots[0]) && owned.owns(slots[1]) && !owned.owns(peer)
    })
    .unwrap()
}

/**
 * Initially limit progress, then provide sustained advance. Small variations
 * exercise the external input on every exchange without changing the order.
 */
fn demand(exchange: u64, size: usize) -> f64 {
    if size > 1 && (1600..1680).contains(&exchange) {
        return -0.02;
    }
    let magnitude = if size > 1 && exchange < 6300 {
        0.02
    } else {
        0.98
    };
    magnitude + (exchange % 13) as f64 * 0.001
}

/**
 * Undo the fixture rotation so the independent mixed geometry and dynamics
 * checks can validate each excursion in its original coordinate system.
 */
fn canonical(batch: &[Setpoint; 3], turns: usize) -> [Setpoint; 3] {
    let (slots, peer) = plane(0);
    let origin = slots.map(|slot| INITIAL[slot]);
    let delta = rotate(
        slots.map(|slot| batch[slot].position - INITIAL[slot]),
        4 - turns % 4,
    );
    let velocity = rotate(slots.map(|slot| batch[slot].velocity), 4 - turns % 4);
    let mut result = INITIAL.map(|position| Setpoint {
        position,
        velocity: 0.,
    });
    for i in 0..2 {
        result[slots[i]] = Setpoint {
            position: origin[i] + delta[i],
            velocity: velocity[i],
        };
    }
    result[peer] = Setpoint {
        position: INITIAL[peer],
        velocity: 0.,
    };
    result
}

/**
 * Identify every departure from rest by its first line direction. Check the
 * entire excursion against the independent mixed path and axis limits, and
 * require a stationary home exchange before the following departure.
 */
fn verify_order(commands: &[[Setpoint; 3]], expected: &[usize]) {
    let (slots, _) = plane(0);
    let mut attempt = 0;
    let mut start = None;
    let mut previous_home = None;
    for (tick, batch) in commands.iter().enumerate() {
        let moving = slots.iter().any(|&slot| batch[slot].velocity != 0.);
        let home = slots.iter().all(|&slot| {
            (batch[slot].position - INITIAL[slot]).abs() < 1e-12 && batch[slot].velocity == 0.
        });
        if start.is_none() && moving {
            if let Some(home_tick) = previous_home {
                assert_eq!(
                    tick,
                    home_tick + 1,
                    "next attempt did not start at settlement"
                );
            }
            let index = *expected.get(attempt).expect("unexpected extra attempt");
            let velocity = rotate(slots.map(|slot| batch[slot].velocity), 4 - index % 4);
            assert!(
                velocity[0] > 0. && velocity[1].abs() < EPS,
                "attempt {attempt} did not depart on path {index}: {velocity:?}"
            );
            start = Some(tick);
        }
        if home && let Some(begin) = start.take() {
            let index = expected[attempt];
            let trace: Vec<_> = commands[begin..=tick]
                .iter()
                .map(|batch| canonical(batch, index))
                .collect();
            verify(&trace, 0, false);
            attempt += 1;
            previous_home = Some(tick);
        }
    }
    assert!(start.is_none(), "last attempt did not return");
    assert_eq!(attempt, expected.len());
}

/**
 * Verify the final flags and attempt outcomes after the source releases its
 * caller-owned status.
 */
fn verify_status(status: &SequenceStatus, size: usize) {
    assert_eq!(status.active, None);
    assert_eq!(status.completed, size);
    assert_eq!(status.items.len(), size);
    assert_eq!(status.last_outcome, Some(TraversalOutcome::ReachedEnd));
    for (index, item) in status.items.iter().enumerate() {
        assert!(item.completed);
        assert_eq!(
            item.attempts,
            if size > 1 && index < 2 { 2 } else { 1 },
            "item {index}"
        );
        assert_eq!(item.attempt.phase, TraversalPhase::Completed);
        assert_eq!(item.attempt.outcome, Some(TraversalOutcome::ReachedEnd));
    }
}

/**
 * Run one sequence with optional pause and resume. The bus checks all heap
 * counters during the actual cyclic interval.
 */
fn run_sequence(size: usize, pause: bool) -> usize {
    let mut status = SequenceStatus::default();
    let result = super::super::run_with_inputs(
        limits(),
        42_000,
        |sample| sequence(sample, size, &mut status),
        move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(())),
                100 if pause => Some(Action::Pause),
                700 if pause => Some(Action::Resume),
                _ => None,
            })
        },
        move |exchange| signal(exchange, demand(exchange, size)),
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(
        result
            .reports
            .iter()
            .any(|report| report.state == Execution::Completed)
    );
    if size > 1 {
        let (slots, _) = plane(0);
        assert!(
            result.commands[1600..1680]
                .iter()
                .any(|batch| batch[slots[0]].velocity < 0.),
            "the first reactive attempt must reverse before timeout"
        );
    }
    verify_status(&status, size);
    let expected = match size {
        1 => vec![0],
        2 => vec![0, 1, 0, 1],
        4 => vec![0, 1, 2, 3, 0, 1],
        _ => unreachable!(),
    };
    verify_order(&result.commands, &expected);
    result
        .reports
        .iter()
        .find(|report| report.state == Execution::Completed)
        .unwrap()
        .sample
        .cycles as usize
}

/**
 * Check the independent peer against a standalone trace while the sequence
 * changes paths, pauses, and finishes.
 */
fn composite_run() {
    let (slots, peer) = plane(0);
    let reference = super::super::run_execution(
        limits(),
        42_000,
        move |sample| Reactive::new(peer, 3, limits(), sample).unwrap(),
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(0.7)),
                100 => Some(Action::Pause),
                700 => Some(Action::Resume),
                40_000 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(reference.outcome, Ok(()));
    let mut status = SequenceStatus::default();
    let result = super::super::run_with_inputs(
        limits(),
        42_000,
        |sample| {
            let sequence = sequence(sample, 2, &mut status);
            let other = Reactive::new(peer, 3, limits(), sample).unwrap();
            Composite::new(sequence, other, &sample.command[..3], |a, b| {
                slots.into_iter().all(|slot| a.owns(slot)) && b.indices().eq([peer])
            })
            .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((Some(()), Some(0.7)))),
                100 => Some(Action::Pause),
                700 => Some(Action::Resume),
                40_000 => Some(Action::Stop),
                _ => None,
            })
        },
        |exchange| signal(exchange, demand(exchange, 2)),
    );
    assert_eq!(result.outcome, Ok(()));
    verify_status(&status, 2);
    verify_order(&result.commands, &[0, 1, 0, 1]);
    assert_eq!(result.commands.len(), reference.commands.len());
    for (tick, (actual, expected)) in result.commands.iter().zip(&reference.commands).enumerate() {
        assert_eq!(actual[peer], expected[peer], "peer differs at tick {tick}");
    }
}

/**
 * Interrupt a later attempt with Stop or invalid input. No completion or
 * retry may be confirmed while the worker brakes.
 */
fn interrupted(fault: bool) {
    let mut status = SequenceStatus::default();
    let result = super::super::run_with_inputs(
        limits(),
        5_000,
        |sample| sequence(sample, 4, &mut status),
        move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(())),
                3500 if !fault => Some(Action::Stop),
                _ => None,
            })
        },
        move |exchange| {
            signal(
                exchange,
                if fault && exchange == 3500 {
                    f64::NAN
                } else {
                    demand(exchange, 4)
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
    assert_eq!(status.completed, 0);
    assert!(status.items.iter().all(|item| !item.completed));
    assert_eq!(status.items[0].attempts, 1);
    assert_eq!(status.items[1].attempts, 1);
    assert!(status.items[2..].iter().all(|item| item.attempts == 0));
    let (slots, _) = plane(0);
    let departure = result
        .commands
        .iter()
        .position(|batch| slots.iter().any(|&slot| batch[slot].velocity != 0.))
        .unwrap();
    let home = result.commands[departure..]
        .iter()
        .position(|batch| {
            slots.iter().all(|&slot| {
                batch[slot].velocity == 0. && (batch[slot].position - INITIAL[slot]).abs() < 1e-12
            })
        })
        .unwrap()
        + departure;
    for (commands, index) in [
        (&result.commands[departure..=home], 0),
        (&result.commands[home + 1..], 1),
    ] {
        let trace: Vec<_> = commands
            .iter()
            .map(|batch| canonical(batch, index))
            .collect();
        verify(&trace, 0, false);
    }
}

/**
 * Exercise several sequence sizes, lifecycle interruptions and composition.
 */
#[test]
fn sequence_mixed_worker_smoke() {
    run_sequence(1, false);
    run_sequence(2, true);
    run_sequence(4, false);
    interrupted(false);
    interrupted(true);
    composite_run();
}

/**
 * Count actual worker exchanges up to completion across varying sequence sizes.
 */
#[test]
#[ignore = "release stress"]
fn million_sequence_worker_exchanges() {
    let mut exchanges = 0;
    for run in 0..128 {
        exchanges += run_sequence([1, 2, 4][run % 3], run % 2 == 0);
        if exchanges >= 1_000_000 {
            break;
        }
    }
    interrupted(false);
    interrupted(true);
    composite_run();
    assert!(exchanges >= 1_000_000, "{exchanges} exchanges");
}
