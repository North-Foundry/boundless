//! Exercise timed mixed paths through the real worker and shared heap guard.

use super::super::{run_execution, run_with_inputs};
use super::{INITIAL, TICKS, geometry, limits, path, plane, verify};
use crate::{
    Composite, Execution, ShutdownError,
    cycle::reactive::tests::signal,
    cycle::{
        Action,
        reactive::{
            Reactive,
            traversal::{TimedTraversalConfig, TraversalOutcome, TraversalPhase, TraversalStatus},
        },
    },
    external_control_workload::noise,
};
use std::time::Duration;

/**
 * Vary the duration independently of the geometry and include off-grid times.
 */
fn config(run: usize, duration: Duration) -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration: duration,
        max_advance_velocity: 2.,
        max_retract_velocity: 1.8,
        return_velocity: 1.6 + (run % 3) as f64 * 0.1,
        periodic: None,
    }
}

/**
 * Supply sustained advance for end runs and frequent signed changes for
 * timeout runs. Positive demand continues after the end run reaches home.
 */
fn demand(exchange: u64, run: usize, end: bool) -> f64 {
    let magnitude = 0.94 + 0.05 * noise(exchange + run as u64).abs();
    if end {
        if !(100..=8_000).contains(&exchange) || !exchange.is_multiple_of(41) {
            magnitude
        } else {
            1.
        }
    } else {
        match (exchange / 53 + run as u64) % 5 {
            0 => -magnitude,
            1 => 0.,
            2 if exchange.is_multiple_of(3) => -1.,
            _ => magnitude,
        }
    }
}

/**
 * Run to completion, including a pause and resume in the timeout case.
 * The worker's simulated bus checks heap counters over the entire cycle.
 */
fn completed_run(run: usize) -> usize {
    let end = run.is_multiple_of(4);
    let duration = if end {
        Duration::from_secs(12)
    } else {
        Duration::from_micros([3_251_500, 4_753_500, 5_251_500][run % 3])
    };
    let mut status = TraversalStatus::default();
    let status_ref = &mut status;
    let result = run_with_inputs(
        limits(),
        TICKS,
        move |sample| {
            path(sample, run)
                .with_timed_traversal(config(run, duration), status_ref)
                .unwrap()
        },
        move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(())),
                150 if !end => Some(Action::Pause),
                950 if !end => Some(Action::Resume),
                _ => None,
            })
        },
        move |exchange| signal(exchange, demand(exchange, run, end)),
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(result.commands.len() >= TICKS);
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(
        status.outcome,
        Some(if end {
            TraversalOutcome::ReachedEnd
        } else {
            TraversalOutcome::TimedOut
        })
    );
    if end {
        assert!(status.elapsed <= duration);
    } else {
        // The pause and its braking do not consume reactive time.
        let period = limits().cycle;
        let steps = duration.as_nanos().div_ceil(period.as_nanos()) as u32;
        assert_eq!(status.elapsed, period * steps);
        let mut states = result.reports.iter().map(|report| report.state);
        for expected in [Execution::Pausing, Execution::Paused, Execution::Running] {
            assert!(states.any(|state| state == expected));
        }
    }
    assert!(
        result
            .reports
            .iter()
            .any(|r| r.state == Execution::Completed)
    );
    let (slots, peer) = plane(run);
    let last = result.commands.last().unwrap();
    for axis in slots {
        assert!((last[axis].position - INITIAL[axis]).abs() < 2e-10);
        assert_eq!(last[axis].velocity, 0.);
    }
    assert_eq!(last[peer].position, INITIAL[peer]);
    assert_eq!(last[peer].velocity, 0.);
    verify(&result.commands, run, false);
    // Exclude the idle tail after settlement from the stress budget.
    result
        .reports
        .iter()
        .find(|r| r.state == Execution::Completed)
        .unwrap()
        .sample
        .cycles as usize
}

/**
 * Stop or fault in each phase. A later valid signal must not start a return
 * or change the latched outcome while the worker brakes.
 */
fn interrupted_run(run: usize, returning: bool, fault: bool) {
    let duration = if returning {
        Duration::from_millis(50)
    } else {
        Duration::from_secs(2)
    };
    let mut status = TraversalStatus::default();
    let status_ref = &mut status;
    let result = run_with_inputs(
        limits(),
        1_200,
        move |sample| {
            path(sample, run)
                .with_timed_traversal(config(run, duration), status_ref)
                .unwrap()
        },
        move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(())),
                150 if !fault => Some(Action::Stop),
                _ => None,
            })
        },
        move |exchange| {
            signal(
                exchange,
                if fault && exchange == 150 {
                    1.01
                } else {
                    demand(exchange, run, true)
                },
            )
        },
    );
    if fault {
        assert_eq!(result.outcome, Err(ShutdownError::Motion("INVALID_INPUT")));
        assert_eq!(result.reports.last().unwrap().state, Execution::Faulted);
    } else {
        assert_eq!(result.outcome, Ok(()));
        assert!(result.reports.iter().any(|r| r.state == Execution::Stopped));
    }
    assert_eq!(
        status.phase,
        if returning {
            TraversalPhase::Returning
        } else {
            TraversalPhase::Reactive
        }
    );
    assert_eq!(
        status.outcome,
        returning.then_some(TraversalOutcome::TimedOut)
    );
    assert_eq!(
        status.elapsed,
        Duration::from_millis(if returning { 50 } else { 149 })
    );
    verify(&result.commands, run, false);
}

/**
 * Compare the independent axis against its standalone worker while the
 * timed path pauses, returns and holds its origin.
 */
#[test]
fn timed_mixed_path_preserves_peer() {
    let run = 1;
    let (slots, peer) = plane(run);
    let reference = run_execution(
        limits(),
        TICKS,
        move |sample| Reactive::new(peer, 3, limits(), sample).unwrap(),
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(0.7)),
                150 => Some(Action::Pause),
                950 => Some(Action::Resume),
                12_000 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(reference.outcome, Ok(()));
    let mut status = TraversalStatus::default();
    let status_ref = &mut status;
    let result = run_with_inputs(
        limits(),
        TICKS,
        move |sample| {
            let path = path(sample, run)
                .with_timed_traversal(config(run, Duration::from_millis(250)), status_ref)
                .unwrap();
            let other = Reactive::new(peer, 3, limits(), sample).unwrap();
            Composite::new(path, other, &sample.command[..3], |a, b| {
                a.owns(slots[0]) && a.owns(slots[1]) && b.indices().eq([peer])
            })
            .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((Some(()), Some(0.7)))),
                150 => Some(Action::Pause),
                950 => Some(Action::Resume),
                12_000 => Some(Action::Stop),
                _ => None,
            })
        },
        move |exchange| signal(exchange, demand(exchange, run, false)),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.phase, TraversalPhase::Completed);
    assert_eq!(status.outcome, Some(TraversalOutcome::TimedOut));
    assert_eq!(result.commands.len(), reference.commands.len());
    for (actual, expected) in result.commands.iter().zip(&reference.commands) {
        assert_eq!(actual[peer], expected[peer]);
    }
    verify(&result.commands, run, false);
}

/**
 * Check that the generated geometries differ across the stress runs and
 * exercise both outcomes and lifecycle interruptions in the ordinary suite.
 */
#[test]
fn timed_mixed_worker_smoke() {
    assert_ne!(geometry(0).2[2].length(), geometry(2).2[2].length());
    completed_run(0);
    completed_run(1);
    for returning in [false, true] {
        for fault in [false, true] {
            interrupted_run(2, returning, fault);
        }
    }
}

/**
 * Count exchanges from the actual simulated bus traces, including the
 * timed executions up to settlement. Also check separate interruptions.
 */
#[test]
#[ignore = "release stress"]
fn million_timed_geometric_worker_exchanges() {
    let mut exchanges = 0;
    for run in 0..256 {
        exchanges += completed_run(run);
        if exchanges >= 1_000_000 {
            break;
        }
    }
    for returning in [false, true] {
        for fault in [false, true] {
            interrupted_run(2, returning, fault);
        }
    }
    assert!(exchanges >= 1_000_000, "{exchanges} exchanges");
}
