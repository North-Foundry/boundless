//! Exercise ordered retries and setup validation on the actual cyclic worker.

use super::{
    INITIAL,
    cyclic_geometry::{self, Geometry},
    geometric::configuration,
    geometric_mapping::stationary,
    run_with_inputs,
};
use crate::{
    Axis, Composite, Execution, MotionSource, ShutdownError,
    cycle::reactive::tests::signal,
    cycle::{
        Action, Sample,
        reactive::{
            Reactive, ReactivePath,
            sequence::{ReactiveTraversalSequence, SequenceStatus},
            traversal::{TimedTraversalConfig, TraversalOutcome, TraversalStatus},
        },
    },
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath};
use std::time::Duration;

/**
 * Four independently prepared cardinal paths on a reordered machine.
 */
fn vector(sample: &Sample, index: usize) -> ReactivePath {
    mapped_vector(sample, index, ["Z", "X", "Y"], configuration().cycle)
}

/**
 * Prepare valid individual bindings that may differ in order or period.
 */
fn mapped_vector(
    sample: &Sample,
    index: usize,
    names: [&str; 3],
    period: Duration,
) -> ReactivePath {
    let slot = 1 + index % 2;
    let axes = names.map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let space = AxisSpace::builder().linear(names[slot]).build().unwrap();
    let start = sample.command[slot].position;
    let distance = if index < 2 { 0.25 } else { -0.25 };
    let line = LinearPath::new(
        space.position([start]).unwrap(),
        space.position([start + distance]).unwrap(),
    )
    .unwrap();
    let limit = AxisKinematicLimit::new(Some(4.), Some(8.), Some(8.), Some(40.)).unwrap();
    let bounds = AxisKinematicLimits::new(space, [limit]).unwrap();
    ReactivePath::on_line(&axes, line, &bounds, period, sample, |o| {
        o.indices().eq([slot])
    })
    .unwrap()
}

/**
 * Distinct limits and off-grid timeouts make configuration swaps visible.
 */
fn config(index: usize) -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_millis(1001 + index as u64 * 40),
        max_advance_velocity: 1. + index as f64 * 0.1,
        max_retract_velocity: 1.,
        return_velocity: 0.8 + index as f64 * 0.15,
        periodic: None,
    }
}

/**
 * Concatenate independently executed single attempts to check every batch,
 * including the last home sample before a change of direction or a retry.
 */
#[test]
fn sequence_round_robin_matches_seven_independent_attempts() {
    let mut expected = Vec::new();
    let mut demands = Vec::new();
    for (index, success) in [
        (0, true),
        (1, false),
        (2, true),
        (3, false),
        (1, true),
        (3, false),
        (3, true),
    ] {
        let demand = if success { 1. } else { 0.08 };
        let mut attempt = TraversalStatus::default();
        let result = run_with_inputs(
            configuration(),
            1000,
            |sample| {
                vector(sample, index)
                    .with_timed_traversal(config(index), &mut attempt)
                    .unwrap()
            },
            |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
            move |tick| signal(tick, demand),
        );
        assert_eq!(result.outcome, Ok(()));
        assert_eq!(
            attempt.outcome,
            Some(if success {
                TraversalOutcome::ReachedEnd
            } else {
                TraversalOutcome::TimedOut
            })
        );
        let end = result
            .reports
            .iter()
            .find(|r| r.state == Execution::Completed)
            .unwrap()
            .sample
            .cycles as usize;
        expected.extend_from_slice(&result.commands[1..end]);
        demands.resize(expected.len(), demand);
    }
    let mut status = SequenceStatus::default();
    let horizon = expected.len() + 20;
    let result = run_with_inputs(
        configuration(),
        horizon,
        |sample| {
            ReactiveTraversalSequence::new(
                (0..4).map(|i| (vector(sample, i), config(i))).collect(),
                &mut status,
                |o| o.indices().eq([1, 2]),
            )
            .unwrap()
        },
        move |tick, _, _| Ok((tick == 1 || tick == horizon - 5).then_some(Action::Start(()))),
        move |tick| signal(tick, demands.get(tick as usize - 1).copied().unwrap_or(1.)),
    );
    assert_eq!(result.outcome, Ok(()));
    for (tick, (batch, reference)) in result.commands.iter().skip(1).zip(&expected).enumerate() {
        assert_eq!(batch, reference, "tick {}", tick + 1);
    }
    assert_eq!(
        result
            .reports
            .iter()
            .find(|r| r.state == Execution::Completed)
            .unwrap()
            .sample
            .cycles as usize,
        expected.len() + 1
    );
    assert!(
        result.commands[expected.len()..]
            .iter()
            .all(|batch| batch == &result.commands[0])
    );
    assert_eq!(status.active, None);
    assert_eq!(status.completed, 4);
    assert_eq!(status.last_outcome, Some(TraversalOutcome::ReachedEnd));
    for (item, attempts) in status.items.iter().zip([1, 2, 1, 3]) {
        assert!(item.completed);
        assert_eq!(item.attempts, attempts);
        assert_eq!(item.attempt.outcome, Some(TraversalOutcome::ReachedEnd));
    }
}

/**
 * A stationary timeout permits exactly one attempt per running tick.
 */
#[test]
fn sequence_one_pending_path_retries_until_stopped() {
    let mut status = SequenceStatus::default();
    let result = run_with_inputs(
        configuration(),
        2040,
        |sample| {
            let config = TimedTraversalConfig {
                max_duration: Duration::from_nanos(1),
                ..config(0)
            };
            ReactiveTraversalSequence::new(vec![(vector(sample, 0), config)], &mut status, |_| true)
                .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 | 2030 => Some(Action::Start(())),
                2001 => Some(Action::Stop),
                _ => None,
            })
        },
        |tick| signal(tick, 0.),
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(
        result
            .reports
            .iter()
            .all(|r| r.state != Execution::Completed)
    );
    assert_eq!(result.reports.last().unwrap().state, Execution::Stopped);
    assert_eq!(status.completed, 0);
    assert_eq!(status.last_outcome, Some(TraversalOutcome::TimedOut));
    assert_eq!(status.items[0].attempts, 2001);
    assert_eq!(status.items[0].attempt.elapsed, Duration::ZERO);
}

/**
 * A fixed sequence can mix all mapped tracker variants.
 */
#[test]
fn sequence_all_geometries_complete_once() {
    let mut status = SequenceStatus::default();
    let result = run_with_inputs(
        configuration(),
        16000,
        |sample| {
            let config = TimedTraversalConfig {
                max_duration: Duration::from_secs(30),
                max_advance_velocity: 3.,
                return_velocity: 2.5,
                ..config(0)
            };
            let paths = [
                Geometry::Line,
                Geometry::Polyline,
                Geometry::Arc,
                Geometry::Mixed,
            ]
            .into_iter()
            .map(|g| (cyclic_geometry::source(sample, g), config))
            .collect();
            ReactiveTraversalSequence::new(paths, &mut status, |_| true).unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        |tick| signal(tick, 1.),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.completed, 4);
    assert!(
        status
            .items
            .iter()
            .all(|item| item.completed && item.attempts == 1)
    );
    assert_eq!(result.reports.last().unwrap().state, Execution::Completed);
    assert_eq!(result.commands.last().unwrap().map(|c| c.position), INITIAL);
}

/**
 * An earlier confirmation survives a stop or fault in a later return.
 */
#[test]
fn sequence_interruption_preserves_only_settled_flags() {
    for fault in [true, false] {
        let mut status = SequenceStatus::default();
        let mut previous = 0.;
        let result = run_with_inputs(
            configuration(),
            1500,
            |sample| {
                ReactiveTraversalSequence::new(
                    (0..3).map(|i| (vector(sample, i), config(i))).collect(),
                    &mut status,
                    |_| true,
                )
                .unwrap()
            },
            move |tick, commands, _| {
                let velocity = commands[2].velocity;
                let returning = velocity < 0. && previous == 0.;
                previous = velocity;
                if returning && fault {
                    return Err(crate::DriveFault::Axis(2));
                }
                Ok(if tick == 1 {
                    Some(Action::Start(()))
                } else if returning {
                    Some(Action::Stop)
                } else {
                    None
                })
            },
            |tick| signal(tick, 1.),
        );
        if fault {
            assert!(matches!(
                result.outcome,
                Err(ShutdownError::Motion("DRIVE_FAULT"))
            ));
        } else {
            assert_eq!(result.outcome, Ok(()));
        }
        assert_eq!(status.completed, 1);
        assert_eq!(status.active, Some(1));
        assert!(status.items[0].completed);
        assert!(!status.items[1].completed);
        assert_eq!(
            status.items[1].attempt.outcome,
            Some(TraversalOutcome::ReachedEnd)
        );
        assert_eq!(status.items[2].attempts, 0);
    }
}

/**
 * Certify the union and reject a peer that overlaps only a future path.
 */
#[test]
fn sequence_validates_origins_authorities_and_future_axes() {
    let sample = stationary();
    let mut other = sample.clone();
    other.command[1].position += 1.;
    other.feedback[1].position += 1.;
    let mut status = SequenceStatus::default();
    let mut reject =
        |paths| assert!(ReactiveTraversalSequence::new(paths, &mut status, |_| true).is_err());
    reject(vec![]);
    for (names, period) in [
        (["Y", "X", "Z"], configuration().cycle),
        (["Z", "X", "Y"], Duration::from_millis(2)),
    ] {
        reject(vec![
            (vector(&sample, 0), config(0)),
            (mapped_vector(&sample, 0, names, period), config(1)),
        ]);
    }
    let mut bound = vector(&sample, 0);
    bound.connect(Some(0));
    reject(vec![(bound, config(0))]);
    reject(vec![
        (vector(&sample, 0), config(0)),
        (vector(&other, 0), config(1)),
    ]);
    for invalid in [
        TimedTraversalConfig {
            channel: 1,
            ..config(1)
        },
        TimedTraversalConfig {
            max_duration: Duration::ZERO,
            ..config(1)
        },
        TimedTraversalConfig {
            return_velocity: f64::NAN,
            ..config(1)
        },
    ] {
        reject(vec![
            (vector(&sample, 0), config(0)),
            (vector(&sample, 1), invalid),
        ]);
    }
    let paths = || {
        vec![
            (vector(&sample, 0), config(0)),
            (vector(&sample, 1), config(1)),
        ]
    };
    assert!(ReactiveTraversalSequence::new(paths(), &mut status, |_| false).is_err());
    let sequence = ReactiveTraversalSequence::new(paths(), &mut status, |_| true).unwrap();
    assert!(sequence.axis_ownership(3).unwrap().indices().eq([1, 2]));
    assert!(sequence.axis_ownership(2).is_err());
    let peer = Reactive::new(2, 3, configuration(), &sample).unwrap();
    assert!(Composite::new(sequence, peer, &sample.command[..3], |_, _| true).is_err());
}

/**
 * A stale process image on the first home exchange cannot authorize
 * selection of a second path, even if the feedback is already stationary.
 */
#[test]
fn sequence_requires_valid_input_through_settlement() {
    let mut status = SequenceStatus::default();
    let result = run_with_inputs(
        configuration(),
        20,
        |sample| {
            let first = TimedTraversalConfig {
                max_duration: Duration::from_nanos(1),
                ..config(0)
            };
            ReactiveTraversalSequence::new(
                vec![(vector(sample, 0), first), (vector(sample, 1), config(1))],
                &mut status,
                |_| true,
            )
            .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        |tick| signal(if tick == 2 { 1 } else { tick }, 0.),
    );
    assert_eq!(result.outcome, Err(ShutdownError::Motion("INVALID_INPUT")));
    assert_eq!(status.active, Some(0));
    assert_eq!(status.last_outcome, None);
    assert_eq!(status.items[1].attempts, 0);
}

/**
 * The public motion output stays pending between the terminal command
 * and its feedback acknowledgement, including for the final item.
 */
#[test]
fn sequence_only_emits_completion_after_final_confirmation() {
    use crate::{CycleContext, MotionOutput, cycle::MotionExecution};
    let mut sample = stationary();
    let mut status = SequenceStatus::default();
    let mut sequence =
        ReactiveTraversalSequence::new(vec![(vector(&sample, 0), config(0))], &mut status, |_| {
            true
        })
        .unwrap();
    let period = configuration().cycle;
    sequence.apply(Action::Start(()), &sample);
    for tick in 1..=1000 {
        sample.inputs.begin(tick);
        signal(tick, 1.).write(&mut sample.inputs);
        let context = CycleContext {
            feedback: &sample.feedback[..3],
            inputs: &sample.inputs,
            period,
            state: Execution::Running,
        };
        match sequence.evaluate(context) {
            MotionOutput::Command(batch) => {
                sample.command[..3].copy_from_slice(batch);
                for (i, point) in batch.iter().enumerate() {
                    sample.feedback[i].position = point.position;
                    sample.feedback[i].velocity = point.velocity;
                }
            }
            MotionOutput::Pending => {
                assert_eq!(sample.command[..3], stationary().command[..3]);
                sequence.settle(&sample, 3, period.as_secs_f64());
                assert_eq!(sequence.status(), (Execution::Completed, None));
                assert_eq!(sequence.evaluate(context), MotionOutput::Completed);
                drop(sequence);
                assert_eq!(status.completed, 1);
                return;
            }
            other => panic!("premature terminal result {other:?}"),
        }
    }
    panic!("missing terminal reference");
}

/**
 * Start rechecks the machine at the actual exchange, including a stationary
 * slot reserved for a later item.
 */
#[test]
fn sequence_refuses_drift_before_activation() {
    let mut status = SequenceStatus::default();
    let result = run_with_inputs(
        configuration(),
        20,
        |sample| {
            ReactiveTraversalSequence::new(
                vec![
                    (vector(sample, 0), config(0)),
                    (vector(sample, 1), config(1)),
                ],
                &mut status,
                |_| true,
            )
            .unwrap()
        },
        |tick, _, feedback| {
            if tick == 3 {
                feedback[2].position += 0.1;
            }
            Ok((tick == 3).then_some(Action::Start(())))
        },
        |tick| signal(tick, 1.),
    );
    assert_eq!(
        result.outcome,
        Err(ShutdownError::Motion("UNSETTLED_REFERENCE"))
    );
    assert_eq!(status.active, None);
    assert!(status.items.iter().all(|item| item.attempts == 0));
}
