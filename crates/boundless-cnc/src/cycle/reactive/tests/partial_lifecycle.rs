//! Partial return settlement and lifecycle through the cyclic worker.

use super::{
    INITIAL,
    cyclic_geometry::{Geometry, source},
    geometric, run_with_inputs,
};
use crate::{
    Composite, Execution, ShutdownError,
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
        atomic::{AtomicU64, Ordering},
    },
    time::Duration,
};

/**
 * Use an internal target on the first line, away from either endpoint.
 */
fn configuration(dwell: Duration) -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_millis(1200),
        max_advance_velocity: 3.,
        max_retract_velocity: 2.,
        return_velocity: 2.,
        periodic: Some(PeriodicRetractionConfig {
            interval: Duration::from_millis(400),
            dwell,
            return_velocity: 2.,
            destination: RetractionDestination::Distance(0.08),
            infeasible: InfeasibleRetractionPolicy::Fault,
        }),
    }
}

/**
 * Delay the first internal terminal feedback, then verify the dwell begins
 * only after the exchanged reference is confirmed. Also exercise zero dwell.
 */
#[test]
fn internal_settlement_and_dwell() {
    for dwell in [Duration::ZERO, Duration::from_millis(200)] {
        let settings = configuration(dwell);
        let mut status = TraversalStatus::default();
        let mut returning = false;
        let mut first_hold = None;
        let result = run_with_inputs(
            geometric::configuration(),
            4000,
            |sample| {
                source(sample, Geometry::Line)
                    .with_timed_traversal(settings, &mut status)
                    .unwrap()
            },
            move |tick, command, feedback| {
                returning |= command[2].velocity < 0.;
                if returning && command[2].velocity == 0. && command[2].position > INITIAL[2] {
                    let start = *first_hold.get_or_insert(tick);
                    if tick < start + 12 {
                        feedback[2].position += 0.01;
                    }
                }
                Ok((tick == 1).then_some(Action::Start(())))
            },
            |exchange| signal(exchange, 1.),
        );
        assert_eq!(result.outcome, Ok(()));
        assert_eq!(status.phase, TraversalPhase::Completed);
        assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
        assert_eq!(status.elapsed, settings.max_duration);
        let retract = status.retraction.unwrap();
        assert!(retract.effective > 0.);
        assert!(!retract.fallback);
        assert!(retract.dwell_complete);
        let reverse = result
            .commands
            .iter()
            .position(|c| c[2].velocity < 0.)
            .unwrap();
        let hold = (reverse..result.commands.len())
            .find(|&i| {
                result.commands[i][2].velocity == 0. && result.commands[i][2].position > INITIAL[2]
            })
            .unwrap();
        let departure = (hold..result.commands.len())
            .find(|&i| result.commands[i][2].position != result.commands[hold][2].position)
            .unwrap();
        let mut returning = false;
        let mut internal_stops = 0;
        for command in &result.commands {
            if command[2].velocity < 0. {
                returning = true;
            } else if returning && command[2].velocity == 0. && command[2].position > INITIAL[2] {
                internal_stops += 1;
                returning = false;
            }
        }
        assert!(internal_stops >= 2, "expected repeated partial returns");
        let final_command = result.commands.last().unwrap();
        assert!((final_command[1].position - INITIAL[1]).abs() < 1e-9);
        assert!((final_command[2].position - INITIAL[2]).abs() < 1e-9);
        assert_eq!(final_command[1].velocity, 0.);
        assert_eq!(final_command[2].velocity, 0.);
        let dwell_ticks = dwell.as_millis() / geometric::configuration().cycle.as_millis();
        assert_eq!(departure - hold, 13 + dwell_ticks as usize);
        assert!(
            result.commands[hold..departure]
                .iter()
                .all(|c| c[1] == result.commands[hold][1] && c[2] == result.commands[hold][2])
        );
    }
}

/**
 * An internal terminal reference must time out on persistent bad feedback.
 */
#[test]
fn internal_settlement_feedback_timeout() {
    let mut status = TraversalStatus::default();
    let mut returning = false;
    let result = run_with_inputs(
        geometric::configuration(),
        4000,
        |sample| {
            source(sample, Geometry::Line)
                .with_timed_traversal(configuration(Duration::from_millis(200)), &mut status)
                .unwrap()
        },
        move |tick, command, feedback| {
            returning |= command[2].velocity < 0.;
            if returning && command[2].velocity == 0. && command[2].position > INITIAL[2] {
                feedback[2].position += 0.01;
            }
            Ok((tick == 1).then_some(Action::Start(())))
        },
        |exchange| signal(exchange, 1.),
    );
    assert_eq!(result.outcome, Err(ShutdownError::Motion("SETTLE_TIMEOUT")));
    assert_eq!(status.phase, TraversalPhase::Settling);
    assert_eq!(status.dwell_elapsed, Duration::ZERO);
    let retract = status.retraction.unwrap();
    assert!(retract.effective > 0. && !retract.dwell_complete);
}

/** Identify the interruption point from exchanged commands. */
#[derive(Clone, Copy, Debug)]
enum InterruptPhase {
    Returning,
    Settling,
    Dwell,
}

/**
 * Pause, stop and fault in each phase. Delayed feedback makes settlement
 * observable separately from dwell at the internal reference.
 */
#[test]
fn partial_lifecycle_matrix() {
    for phase in [
        InterruptPhase::Returning,
        InterruptPhase::Settling,
        InterruptPhase::Dwell,
    ] {
        for interruption in 0..3 {
            let fault_exchange = Arc::new(AtomicU64::new(u64::MAX));
            let input_fault = Arc::clone(&fault_exchange);
            let event = Arc::new(AtomicU64::new(0));
            let event_control = Arc::clone(&event);
            let mut status = TraversalStatus::default();
            let mut returning = false;
            let mut hold_tick = None;
            let mut resume_at = None;
            let result = run_with_inputs(
                geometric::configuration(),
                5000,
                |sample| {
                    source(sample, Geometry::Line)
                        .with_timed_traversal(
                            configuration(Duration::from_millis(200)),
                            &mut status,
                        )
                        .unwrap()
                },
                move |tick, command, feedback| {
                    returning |= command[2].velocity < 0.;
                    if returning && command[2].velocity == 0. && command[2].position > INITIAL[2] {
                        hold_tick.get_or_insert(tick);
                    }
                    if hold_tick.is_some_and(|t| tick < t + 12) {
                        feedback[2].position += 0.01;
                    }
                    if tick == 1 {
                        return Ok(Some(Action::Start(())));
                    }
                    if event_control.load(Ordering::Relaxed) == 0 {
                        let ready = match phase {
                            InterruptPhase::Returning => returning && command[2].velocity < -0.1,
                            InterruptPhase::Settling => hold_tick.is_some_and(|t| tick == t + 2),
                            InterruptPhase::Dwell => hold_tick.is_some_and(|t| tick == t + 18),
                        };
                        if ready {
                            event_control.store(tick as u64, Ordering::Relaxed);
                            return Ok(match interruption {
                                0 => {
                                    resume_at = Some(tick + 400);
                                    Some(Action::Pause)
                                }
                                1 => Some(Action::Stop),
                                _ => {
                                    fault_exchange.store(tick as u64, Ordering::Relaxed);
                                    None
                                }
                            });
                        }
                    }
                    Ok((resume_at == Some(tick)).then_some(Action::Resume))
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
            assert_ne!(event.load(Ordering::Relaxed), 0, "{phase:?}");
            match interruption {
                0 => {
                    assert_eq!(result.outcome, Ok(()), "{phase:?}");
                    assert!(result.reports.iter().any(|r| r.state == Execution::Paused));
                    assert_eq!(status.phase, TraversalPhase::Completed, "{phase:?}");
                    assert_eq!(status.elapsed, configuration(Duration::ZERO).max_duration);
                }
                1 => {
                    assert_eq!(result.outcome, Ok(()), "{phase:?}");
                    assert_eq!(result.reports.last().unwrap().state, Execution::Stopped);
                    assert_eq!(status.outcome, None);
                }
                _ => {
                    assert_eq!(
                        result.outcome,
                        Err(ShutdownError::Motion("INVALID_INPUT")),
                        "{phase:?}"
                    );
                    assert_eq!(result.reports.last().unwrap().state, Execution::Faulted);
                    assert_eq!(status.outcome, None);
                }
            }
            assert!(result.reports.last().unwrap().sample.settled(3));
            assert!(status.retraction.is_some());
        }
    }
}

/**
 * A partial return must leave independent axis commands untouched, including
 * while the path is holding its internal reference.
 */
#[test]
fn partial_composes_with_independent_axis() {
    let settings = configuration(Duration::from_millis(200));
    let limits = geometric::configuration();
    let mut solo_status = TraversalStatus::default();
    let solo = run_with_inputs(
        limits,
        3000,
        |sample| {
            source(sample, Geometry::Line)
                .with_timed_traversal(settings, &mut solo_status)
                .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        |exchange| signal(exchange, 1.),
    );
    let mut pair_status = TraversalStatus::default();
    let pair = run_with_inputs(
        limits,
        3000,
        |sample| {
            let xy = source(sample, Geometry::Line)
                .with_timed_traversal(settings, &mut pair_status)
                .unwrap();
            let z = Reactive::new(0, 3, limits, sample).unwrap();
            Composite::new(xy, z, &sample.command[..3], |a, b| {
                a.indices().eq([1, 2]) && b.indices().eq([0])
            })
            .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start((Some(()), Some(1.))))),
        |exchange| signal(exchange, 1.),
    );
    assert_eq!(solo.outcome, Ok(()));
    assert_eq!(pair.outcome, Ok(()));
    assert_eq!(solo_status, pair_status);
    // The independent axis takes additional exchanges to stop on disconnect.
    for (a, b) in solo.commands[..3000].iter().zip(&pair.commands[..3000]) {
        assert_eq!(&a[1..], &b[1..]);
    }
    assert!(
        pair.commands.windows(2).any(|w| {
            w[0][2].position > INITIAL[2] && w[0][2] == w[1][2] && w[1][0].velocity > 0.
        })
    );
}

/**
 * A successful first path remains complete while the second path retries
 * after partial returns and a final return to the common origin.
 */
#[test]
fn partial_sequence_preserves_success_and_attempt_order() {
    let mut first = configuration(Duration::ZERO);
    first.periodic = None;
    first.max_duration = Duration::from_secs(10);
    let second = configuration(Duration::from_millis(200));
    let mut status = SequenceStatus::default();
    let result = run_with_inputs(
        geometric::configuration(),
        8000,
        |sample| {
            ReactiveTraversalSequence::new(
                vec![
                    (source(sample, Geometry::Line), first),
                    (source(sample, Geometry::Line), second),
                ],
                &mut status,
                |owned| owned.indices().eq([1, 2]),
            )
            .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        |exchange| signal(exchange, 1.),
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(status.items[0].completed);
    assert!(!status.items[1].completed);
    assert_eq!(status.completed, 1);
    assert_eq!(status.items[0].attempts, 1);
    assert!(status.items[1].attempts >= 2);
    assert_eq!(status.active, Some(1));
    assert_eq!(
        status.items[0].attempt.outcome,
        Some(TraversalOutcome::ReachedEnd)
    );
}

/**
 * After dwell, an external negative demand can cross the former floor.
 * The final timeout return must still reach the permanent origin.
 */
#[test]
fn resume_can_cross_the_previous_internal_limit() {
    let mut settings = configuration(Duration::from_millis(200));
    // End the attempt before a second periodic trigger during negative travel.
    settings.max_duration = Duration::from_millis(796);
    let resume_exchange = Arc::new(AtomicU64::new(u64::MAX));
    let input_resume = Arc::clone(&resume_exchange);
    let control_resume = Arc::clone(&resume_exchange);
    let mut status = TraversalStatus::default();
    let mut returning = false;
    let mut first_hold = None;
    let result = run_with_inputs(
        geometric::configuration(),
        4000,
        |sample| {
            source(sample, Geometry::Line)
                .with_timed_traversal(settings, &mut status)
                .unwrap()
        },
        move |tick, command, _| {
            returning |= command[2].velocity < 0.;
            if returning && command[2].velocity == 0. && command[2].position > INITIAL[2] {
                first_hold.get_or_insert(tick);
            }
            // The first possible resume is after the feedback exchange
            // and the configured dwell. Keep the new demand negative.
            let dwell_ticks = settings.periodic.unwrap().dwell.as_millis()
                / geometric::configuration().cycle.as_millis();
            if first_hold.is_some_and(|hold| tick == hold + dwell_ticks as usize + 1) {
                control_resume.store(tick as u64, Ordering::Relaxed);
            }
            Ok((tick == 1).then_some(Action::Start(())))
        },
        move |exchange| {
            signal(
                exchange,
                if exchange >= input_resume.load(Ordering::Relaxed) {
                    -1.
                } else {
                    1.
                },
            )
        },
    );
    assert_eq!(result.outcome, Ok(()));
    let change = resume_exchange.load(Ordering::Relaxed) as usize;
    assert!(change < result.commands.len());
    let hold = result.commands[..change]
        .iter()
        .rposition(|c| c[2].velocity == 0. && c[2].position > INITIAL[2])
        .unwrap();
    let floor = result.commands[hold][2].position;
    let remaining_reactive_ticks = (settings.max_duration - settings.periodic.unwrap().interval)
        .as_millis()
        / geometric::configuration().cycle.as_millis();
    // Exclude the final programmed return: the external request must cross
    // the old floor while reactive control still owns the velocity.
    let last_reactive_exchange = change + remaining_reactive_ticks as usize;
    assert!(
        result.commands[change..last_reactive_exchange]
            .iter()
            .any(|c| c[2].position < floor)
    );
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
    let last = result.commands.last().unwrap();
    assert!((last[1].position - INITIAL[1]).abs() < 1e-9);
    assert!((last[2].position - INITIAL[2]).abs() < 1e-9);
    assert_eq!(last[1].velocity, 0.);
    assert_eq!(last[2].velocity, 0.);
}
