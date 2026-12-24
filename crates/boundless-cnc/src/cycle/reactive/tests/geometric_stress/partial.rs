//! Exercise partial periodic returns through the simulated cyclic worker.

use super::{limits, plane, verify};
use crate::{
    Axis, Composite, Execution, Setpoint, ShutdownError,
    cycle::{
        Action, Sample,
        reactive::{
            Reactive, ReactivePath,
            sequence::{ReactiveTraversalSequence, SequenceStatus},
            traversal::{
                InfeasibleRetractionPolicy, PeriodicRetractionConfig, RetractionDestination,
                TimedTraversalConfig, TraversalOutcome, TraversalPhase, TraversalStatus,
            },
        },
    },
    external_control_workload::signal,
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};

/**
 * Use the same scalar units and off-grid timing as the periodic fixture.
 */
fn config(distance: f64, policy: InfeasibleRetractionPolicy) -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_millis(1_500),
        max_advance_velocity: 2.,
        max_retract_velocity: 1.8,
        return_velocity: 1.7,
        periodic: Some(PeriodicRetractionConfig {
            interval: Duration::from_micros(180_500),
            dwell: Duration::from_micros(43_500),
            return_velocity: 1.6,
            destination: RetractionDestination::Distance(distance),
            infeasible: policy,
        }),
    }
}

/**
 * Check the retained trigger and destination independently of the tracker.
 */
fn check_destination(status: &TraversalStatus, distance: f64) {
    let retraction = status.retraction.expect("no periodic trigger");
    assert!(retraction.trigger.is_finite() && retraction.trigger >= 0.);
    let nominal = (retraction.trigger - distance).max(0.);
    assert!((retraction.nominal - nominal).abs() < 1e-12);
    if retraction.fallback {
        assert_eq!(retraction.effective, 0.);
    } else {
        assert!((retraction.effective - nominal).abs() < 1e-12);
    }
}

/**
 * Run repeated partial returns with varying geometry, demand and pause points.
 * The shared bus checks all heap counters; the shared projection checks
 * geometry, velocity, acceleration, jerk and continuity on every exchange.
 */
fn partial_run(run: usize) -> usize {
    let distance = [0.02, 0.07, 0.15, 2.][run % 4];
    let mut status = TraversalStatus::default();
    let status_ref = &mut status;
    let result = super::super::run_with_inputs(
        limits(),
        8_000,
        move |sample| {
            super::path(sample, run)
                .with_timed_traversal(
                    config(distance, InfeasibleRetractionPolicy::ReturnToOrigin),
                    status_ref,
                )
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
        move |exchange| {
            let demand = match (exchange / 37 + run as u64) % 9 {
                0 if run.is_multiple_of(2) => -0.65,
                1 if run.is_multiple_of(2) => 0.,
                _ => 0.9 + (exchange % 11) as f64 * 0.005,
            };
            signal(exchange, demand)
        },
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert!(status.outcome.is_some());
    check_destination(&status, distance);
    assert!(status.retraction.unwrap().dwell_complete);
    if run % 2 == 1 {
        assert!(!status.retraction.unwrap().fallback);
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
 * Prepare a long straight path to reverse away from both endpoints.
 */
fn straight_path(sample: &Sample) -> ReactivePath {
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let line = LinearPath::new(
        space.position([-20., 11.]).unwrap(),
        space.position([-20., 20.]).unwrap(),
    )
    .unwrap();
    let bound = AxisKinematicLimit::new(Some(2.), Some(20.), None, Some(200.)).unwrap();
    let bounds = AxisKinematicLimits::new(space, [bound; 2]).unwrap();
    ReactivePath::on_line(&axes, line, &bounds, limits().cycle, sample, |owned| {
        owned.indices().eq([1, 2])
    })
    .unwrap()
}

/**
 * Check the independent line geometry and finite differences for the
 * infeasible-bound fixture, including the stationary unowned axis.
 */
fn verify_straight(commands: &[[Setpoint; 3]]) {
    let mut previous = super::INITIAL.map(|position| Setpoint {
        position,
        velocity: 0.,
    });
    let mut acceleration = 0.;
    let mut negative = false;
    for batch in commands {
        assert_eq!(batch[0], previous[0]);
        assert_eq!(batch[1], previous[1]);
        let now = batch[2];
        let old = previous[2];
        assert!(now.position.is_finite() && now.velocity.is_finite());
        assert!((11. - 1e-10..=20. + 1e-10).contains(&now.position));
        assert!(now.velocity.abs() <= 2. + 1e-10);
        assert!(
            (now.position - old.position - old.velocity * 0.001).abs()
                <= 20. * 0.001_f64.powi(2) / 2. + 2e-10
        );
        let next = (now.velocity - old.velocity) / 0.001;
        assert!(next.abs() <= 20. + 1e-7);
        assert!((next - acceleration).abs() <= 200. * 0.001 + 1e-7);
        negative |= now.velocity < -0.01;
        acceleration = next;
        previous = *batch;
    }
    assert!(negative, "fixture did not reverse");
}

/**
 * Force a trigger during negative travel with a very short requested distance.
 * Reverse before the first deadline, while still away from the origin.
 */
fn infeasible_run(fault: bool) -> usize {
    let mut status = TraversalStatus::default();
    let status_ref = &mut status;
    let mut policy = config(
        0.000001,
        if fault {
            InfeasibleRetractionPolicy::Fault
        } else {
            InfeasibleRetractionPolicy::ReturnToOrigin
        },
    );
    policy.periodic.as_mut().unwrap().interval = Duration::from_millis(500);
    policy.max_duration = Duration::from_millis(501);
    let result = super::super::run_with_inputs(
        limits(),
        6_000,
        move |sample| {
            straight_path(sample)
                .with_timed_traversal(policy, status_ref)
                .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        |exchange| signal(exchange, if exchange < 250 { 1. } else { -1. }),
    );
    if fault {
        assert_eq!(
            result.outcome,
            Err(ShutdownError::Motion("RETRACTION_INFEASIBLE"))
        );
        assert!(status.retraction.is_none());
    } else {
        check_destination(&status, 0.000001);
        let retraction = status.retraction.unwrap();
        assert_eq!(result.outcome, Ok(()));
        assert!(retraction.fallback, "{status:?}");
        assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
        assert!(retraction.dwell_complete);
    }
    verify_straight(&result.commands);
    result.commands.len()
}

/**
 * Exercise a timed sequence with an independently moving peer. Compare that
 * peer against its standalone execution to check ownership at every exchange.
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
                .map(|run| {
                    let mut cfg = config(
                        [0.02, 0.07][run],
                        InfeasibleRetractionPolicy::ReturnToOrigin,
                    );
                    cfg.periodic.as_mut().unwrap().interval = Duration::from_millis(80);
                    cfg.max_duration = Duration::from_millis(400);
                    (super::path(sample, 0), cfg)
                })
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
            .all(|item| !item.completed && item.attempts >= 2)
    );
    assert_eq!(result.commands.len(), reference.commands.len());
    for (actual, expected) in result.commands.iter().zip(&reference.commands) {
        assert_eq!(actual[peer], expected[peer]);
    }
    verify(&result.commands, 0, false);
    12_000
}

/**
 * Interrupt return, settlement or dwell using observed interior stationary
 * commands. Fault injection is latched through the process input channel.
 */
fn interrupted(dwell: bool, fault: bool) {
    let invalid = Arc::new(AtomicBool::new(false));
    let control_invalid = Arc::clone(&invalid);
    let mut status = TraversalStatus::default();
    let status_ref = &mut status;
    let (slots, _) = plane(0);
    let mut returning = false;
    let mut stationary = 0;
    let mut triggered = false;
    let result = super::super::run_with_inputs(
        limits(),
        2_000,
        move |sample| {
            super::path(sample, 0)
                .with_timed_traversal(
                    config(0.02, InfeasibleRetractionPolicy::ReturnToOrigin),
                    status_ref,
                )
                .unwrap()
        },
        move |tick, batch, _| {
            if tick == 1 {
                return Ok(Some(Action::Start(())));
            }
            returning |= batch[slots[0]].velocity < -0.01;
            let held = slots.iter().all(|&axis| batch[axis].velocity == 0.);
            if returning && held {
                stationary += 1;
            }
            if !triggered && returning && if dwell { stationary >= 8 } else { !held } {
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
    check_destination(&status, 0.02);
    assert_eq!(status.outcome, None);
    assert!(status.elapsed < Duration::from_millis(500));
    verify(&result.commands, 0, false);
}

/**
 * Check partial returns, fallback, interruptions and ownership in a short run.
 */
#[test]
fn partial_mixed_worker_smoke() {
    for run in 0..4 {
        partial_run(run);
    }
    infeasible_run(false);
    infeasible_run(true);
    composite_sequence();
    for dwell in [false, true] {
        for fault in [false, true] {
            interrupted(dwell, fault);
        }
    }
}

/**
 * Count actual worker exchanges across deterministic partial return fixtures.
 */
#[test]
#[ignore = "release stress"]
fn million_partial_worker_exchanges() {
    let mut exchanges = 0;
    for run in 0..256 {
        exchanges += partial_run(run);
        if run.is_multiple_of(8) {
            exchanges += composite_sequence();
            exchanges += infeasible_run(false);
            exchanges += infeasible_run(true);
        }
        if exchanges >= 1_000_000 {
            break;
        }
    }
    for dwell in [false, true] {
        for fault in [false, true] {
            interrupted(dwell, fault);
        }
    }
    assert!(exchanges >= 1_000_000, "{exchanges} exchanges");
}
