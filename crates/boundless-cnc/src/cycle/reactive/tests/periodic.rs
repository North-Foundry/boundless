//! Cross-check temporary returns against the original velocity-controlled paths.

use super::{
    cyclic_geometry::{Geometry, source},
    geometric::{configuration, geometry},
    geometric_mapping::stationary,
    run_execution, run_with_inputs,
};
use crate::{
    Execution,
    cycle::{
        Action,
        reactive::{
            sequence::{ReactiveTraversalSequence, SequenceStatus},
            traversal::{
                InfeasibleRetractionPolicy, PeriodicRetractionConfig, RetractionDestination,
                TimedTraversalConfig, TraversalOutcome, TraversalPhase, TraversalStatus,
            },
        },
    },
    external_control_workload::signal,
};
use boundless_runtime::ReactiveGeometricPath;
use std::time::Duration;

/**
 * Distinguish the two return speeds from the external authority.
 */
fn config(interval: Duration, dwell: Duration, budget: Duration) -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: budget,
        max_advance_velocity: 3.,
        max_retract_velocity: 1.5,
        return_velocity: 2.5,
        periodic: Some(PeriodicRetractionConfig {
            destination: RetractionDestination::Origin,
            infeasible: InfeasibleRetractionPolicy::Fault,
            interval,
            dwell,
            return_velocity: 2.,
        }),
    }
}

/**
 * Check ceiling representability and validation before reserving status slots.
 */
#[test]
fn periodic_setup_is_transactional() {
    let sample = stationary();
    let tick = configuration().cycle;
    let valid = config(tick, Duration::ZERO, Duration::MAX);
    let mut invalid = vec![
        config(Duration::ZERO, tick, tick),
        config(Duration::MAX, tick, tick),
        config(tick, Duration::MAX, tick),
    ];
    for speed in [0., -1., f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut settings = valid;
        settings.periodic.as_mut().unwrap().return_velocity = speed;
        invalid.push(settings);
    }
    for settings in invalid {
        let mut status = TraversalStatus {
            elapsed: tick,
            ..Default::default()
        };
        assert!(
            source(&sample, Geometry::Line)
                .with_timed_traversal(settings, &mut status)
                .is_err()
        );
        assert_eq!(status.elapsed, tick);
        let mut sequence = SequenceStatus {
            completed: 7,
            ..Default::default()
        };
        let paths = vec![
            (source(&sample, Geometry::Line), valid),
            (source(&sample, Geometry::Arc), settings),
        ];
        assert!(ReactiveTraversalSequence::new(paths, &mut sequence, |_| true).is_err());
        assert_eq!(sequence.completed, 7);
    }
}

/**
 * Mirror an independently driven excursion twice. A changed input on the
 * first resumed exchange must take effect without replaying the old target.
 */
#[test]
fn periodic_returns_retrace_every_geometry_and_preserve_budget() {
    let period = configuration().cycle;
    let interval = 520;
    for (shape, retreat, hold) in [
        (Geometry::Line, true, 0),
        (Geometry::Polyline, false, 2),
        (Geometry::Arc, false, 1),
        (Geometry::Mixed, false, 3),
    ] {
        let demand = move |tick| {
            if retreat && tick > interval - 220 {
                -1.
            } else {
                1.
            }
        };
        let reference = run_execution(
            configuration(),
            2500,
            |sample| source(sample, shape),
            move |tick, _, _| {
                let speed = if tick > interval {
                    -2.
                } else if demand(tick) < 0. {
                    -1.5
                } else {
                    3.
                };
                Ok((tick < 2400).then_some(Action::Start(speed)))
            },
        );
        assert_eq!(reference.outcome, Ok(()));
        let origin = reference.commands[0];
        let home = (interval..2400)
            .find(|&i| reference.commands[i] == origin)
            .unwrap();
        assert!(home > interval);
        if retreat {
            assert!(reference.commands[interval][1].velocity > 0.);
        }
        let span = home + hold;
        let settings = config(
            period * interval as u32 - Duration::from_nanos(1),
            (period * hold as u32).saturating_sub(Duration::from_nanos(1)),
            period * (2 * interval + 1) as u32,
        );
        let mut status = TraversalStatus::default();
        let actual = run_with_inputs(
            configuration(),
            2 * span + 20,
            |sample| {
                source(sample, shape)
                    .with_timed_traversal(settings, &mut status)
                    .unwrap()
            },
            |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
            move |tick| {
                let local = (tick as usize - 1) % span + 1;
                let input = if tick as usize > 2 * span {
                    -1.
                } else if local <= interval {
                    demand(local)
                } else {
                    1.
                };
                signal(tick, input)
            },
        );
        assert_eq!(actual.outcome, Ok(()));
        for start in [0, span] {
            for i in 1..=span {
                assert_eq!(
                    actual.commands[start + i],
                    reference.commands[i],
                    "{shape:?} at {}",
                    start + i
                );
            }
        }
        assert_eq!(actual.commands[2 * span + 1], origin);
        assert_eq!(status.phase, TraversalPhase::Completed);
        assert_eq!(status.elapsed, settings.max_duration);
        assert_eq!(status.periodic_elapsed, period);
        assert_eq!(status.dwell_elapsed, Duration::ZERO);
        assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
        assert_eq!(
            actual
                .reports
                .iter()
                .find(|r| r.state == Execution::Completed)
                .unwrap()
                .sample
                .cycles as usize,
            2 * span + 2
        );
    }
}

/**
 * The final return wins all ties, even if a periodic hold would outlast the run.
 */
#[test]
fn periodic_deadline_loses_to_end_and_timeout() {
    let period = configuration().cycle;
    let (elements, bounds) = geometry();
    let mut path = ReactiveGeometricPath::new(elements, &bounds).unwrap();
    let end = (1..2500)
        .find(|_| {
            let state = path.tick(3., period).unwrap();
            state.position == path.length().value()
                && state.velocity == 0.
                && state.acceleration == 0.
        })
        .unwrap();
    for (tick, budget, outcome) in [
        (end, end, TraversalOutcome::ReachedEnd),
        (end, end + 1, TraversalOutcome::ReachedEnd),
        (75, 75, TraversalOutcome::TimedOut),
    ] {
        for destination in [
            RetractionDestination::Origin,
            RetractionDestination::Distance(f64::MIN_POSITIVE),
        ] {
            let mut settings = config(period * tick, Duration::from_secs(60), period * budget);
            settings.periodic.as_mut().unwrap().destination = destination;
            let mut status = TraversalStatus::default();
            let run = run_with_inputs(
                configuration(),
                5000,
                |sample| {
                    super::geometric::source(sample)
                        .with_timed_traversal(settings, &mut status)
                        .unwrap()
                },
                |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
                |tick| signal(tick, 1.),
            );
            assert_eq!(run.outcome, Ok(()));
            assert_eq!(status.phase, TraversalPhase::Completed);
            assert_eq!(status.elapsed, period * tick);
            assert_eq!(status.outcome, Some(outcome));
            assert!(status.retraction.is_none());
        }
    }
}

/**
 * A pending successor stays
 * untouched until expiry. The next true attempt gets fresh timer storage.
 */
#[test]
fn periodic_holds_do_not_rotate_or_restart_a_sequence() {
    let period = configuration().cycle;
    for (cycles, attempts) in [(12, 1), (23, 2)] {
        let mut status = SequenceStatus::default();
        let settings = config(Duration::from_nanos(1), period * 2, period * 5);
        let run = run_with_inputs(
            configuration(),
            cycles,
            |sample| {
                ReactiveTraversalSequence::new(
                    vec![
                        (source(sample, Geometry::Mixed), settings),
                        (source(sample, Geometry::Arc), settings),
                    ],
                    &mut status,
                    |_| true,
                )
                .unwrap()
            },
            |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
            |tick| signal(tick, 0.),
        );
        assert_eq!(run.outcome, Ok(()));
        assert_eq!(status.completed, 0);
        assert!(status.items.iter().all(|i| !i.completed));
        assert_eq!(status.items[0].attempts, 1);
        assert_eq!(status.items[1].attempts, attempts - 1);
        assert_eq!(status.active, Some(attempts as usize - 1));
        if attempts == 1 {
            assert_eq!(status.last_outcome, None);
            assert_eq!(status.items[0].attempt.outcome, None);
            assert_eq!(status.items[0].attempt.elapsed, period * 4);
        } else {
            assert_eq!(status.last_outcome, Some(TraversalOutcome::TimedOut));
            assert_eq!(status.items[0].attempt.elapsed, period * 5);
            assert_eq!(status.items[1].attempt.elapsed, period * 3);
        }
    }
}

/**
 * A pause after the first held period must preserve the remaining two.
 * The current input on the first newly authorized tick controls departure.
 */
#[test]
fn periodic_pause_preserves_remaining_dwell_ticks() {
    let tick = configuration().cycle;
    let mut status = TraversalStatus::default();
    let result = run_with_inputs(
        configuration(),
        18,
        |sample| {
            source(sample, Geometry::Line)
                .with_timed_traversal(config(tick, tick * 3, tick * 2), &mut status)
                .unwrap()
        },
        |n, _, _| {
            Ok(match n {
                1 => Some(Action::Start(())),
                3 => Some(Action::Pause),
                10 => Some(Action::Resume),
                _ => None,
            })
        },
        |n| signal(n, if n == 12 { 1. } else { -1. }),
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(
        result.commands[..12]
            .iter()
            .all(|c| *c == result.commands[0])
    );
    assert_ne!(result.commands[12], result.commands[0]);
    assert_eq!(status.elapsed, tick * 2);
    assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
}

/**
 * The first success stays marked during subsequent holds on a second slot.
 */
#[test]
fn periodic_sequence_preserves_confirmed_successes() {
    let tick = configuration().cycle;
    let mut status = SequenceStatus::default();
    let mut first = config(tick, Duration::ZERO, Duration::from_secs(10));
    first.periodic = None;
    let second = config(tick * 20, tick * 3, Duration::from_secs(30));
    let run = run_with_inputs(
        configuration(),
        3000,
        |sample| {
            ReactiveTraversalSequence::new(
                vec![
                    (source(sample, Geometry::Line), first),
                    (source(sample, Geometry::Arc), second),
                ],
                &mut status,
                |_| true,
            )
            .unwrap()
        },
        |n, _, _| Ok((n == 1).then_some(Action::Start(()))),
        |n| signal(n, 1.),
    );
    assert_eq!(run.outcome, Ok(()));
    assert_eq!(status.active, Some(1));
    assert_eq!(status.completed, 1);
    assert_eq!(status.last_outcome, Some(TraversalOutcome::ReachedEnd));
    assert!(status.items[0].completed);
    assert!(!status.items[1].completed);
    assert!(status.items.iter().all(|item| item.attempts == 1));
    assert!(status.items[1].attempt.elapsed > tick * 40);
    assert_eq!(status.items[1].attempt.outcome, None);
}
