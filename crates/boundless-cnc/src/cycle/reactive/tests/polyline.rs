//! Exercise reactive polylines through the cyclic drive worker.

use super::{INITIAL, limits, run_execution};
use crate::{
    Axis, Composite, DriveState, Error, Execution, Limits, MotionSource, ShutdownError,
    cycle::{
        Action, MotionExecution, Sample,
        reactive::{PathStatus, ReactivePath},
    },
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath};
use std::time::Duration;

/**
 * Use three connected legs with machine slots deliberately reordered.
 */
fn geometry() -> ([Axis; 3], Vec<LinearPath>, AxisKinematicLimits) {
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let space = AxisSpace::builder()
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let point = |y, z| space.position([y, z]).unwrap();
    let segments = vec![
        LinearPath::new(point(11., 7.), point(3., 13.)).unwrap(),
        LinearPath::new(point(3., 13.), point(3., 16.)).unwrap(),
        LinearPath::new(point(3., 16.), point(7., 16.)).unwrap(),
    ];
    let limit = |v, a, j| AxisKinematicLimit::new(Some(v), Some(a), Some(a), Some(j)).unwrap();
    let limits = AxisKinematicLimits::new(space, [limit(3., 8., 40.), limit(8., 4., 16.)]).unwrap();
    (axes, segments, limits)
}

/**
 * Bind only Y and Z and require their original command to match the origin.
 */
fn polyline(sample: &Sample) -> ReactivePath {
    let (axes, segments, path_limits) = geometry();
    ReactivePath::on_polyline(
        &axes,
        segments,
        &path_limits,
        Duration::from_millis(4),
        sample,
        |owned| owned.indices().eq([0, 2]),
    )
    .unwrap()
}

/**
 * Use the worker's fixed cycle for the source and simulated bus.
 */
fn configuration() -> Limits {
    Limits {
        cycle: Duration::from_millis(4),
        ..limits()
    }
}

/**
 * Seed the bus-order references at the first polyline vertex.
 */
fn origin() -> Sample {
    let mut sample = Sample::default();
    for (index, position) in [7., INITIAL[1], 11.].into_iter().enumerate() {
        sample.command[index].position = position;
        sample.feedback[index].position = position;
        sample.feedback[index].state = DriveState::Enabled;
    }
    sample
}

/**
 * Cross all legs, stop at the far endpoint, then retrace the same geometry.
 */
#[test]
fn worker_traverses_and_retraces_polyline_endpoints() {
    let result = run_execution(configuration(), 5300, polyline, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(20.)),
            2500 => Some(Action::Start(-20.)),
            4900 => Some(Action::Start(20.)),
            5100 => Some(Action::Stop),
            _ => None,
        })
    });
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(result.commands[2498][0].position, 16.);
    assert_eq!(result.commands[2498][2].position, 7.);
    assert!(result.commands[2498][0].velocity.abs() < 1e-10);
    assert!(result.commands[2500][2].velocity < 0.);
    assert!(result.commands[4000][0].velocity < 0.);
    assert_eq!(result.commands[4899][0].position, 7.);
    assert_eq!(result.commands[4899][2].position, 11.);
    assert!(result.commands[4900][0].velocity > 0.);
    assert!((result.commands[4900][0].position - INITIAL[0]).abs() < 1e-6);
    assert!(
        result
            .commands
            .iter()
            .all(|command| command[1].position == INITIAL[1] && command[1].velocity == 0.)
    );
}

/**
 * Exercise retargeting within a leg without a velocity jump.
 */
#[test]
fn worker_reverses_inside_leg_and_tracks_repeated_targets() {
    let result = run_execution(configuration(), 1500, polyline, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(2.)),
            220 => Some(Action::Start(0.7)),
            350 => Some(Action::Start(-2.)),
            500 => Some(Action::Start(2.)),
            900 => Some(Action::Start(-2.)),
            _ => None,
        })
    });
    assert_eq!(result.outcome, Ok(()));
    assert!((result.commands[219][0].velocity - 1.2).abs() < 1e-9);
    assert!((result.commands[349][0].velocity - 0.42).abs() < 1e-9);
    let mut signs = (false, false);
    for pair in result.commands.windows(2) {
        let before = pair[0][0].velocity;
        let after = pair[1][0].velocity;
        signs.0 |= before > 0. && after < 0.;
        signs.1 |= before < 0. && after > 0.;
        assert!((after - before).abs() <= 8. * configuration().cycle.as_secs_f64() + 1e-9);
    }
    assert!(signs.0 && signs.1);
}

/**
 * Pause and resume preserve the stopped position and retained target.
 */
#[test]
fn worker_pause_resume_stop_and_start_have_continuous_references() {
    let result = run_execution(configuration(), 1400, polyline, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(2.)),
            220 => Some(Action::Pause),
            450 => Some(Action::Start(-1.)),
            500 => Some(Action::Resume),
            700 => Some(Action::Start(-8.)),
            1200 => Some(Action::Stop),
            _ => None,
        })
    });
    assert_eq!(result.outcome, Ok(()));
    let paused = result
        .reports
        .iter()
        .find(|report| report.state == Execution::Paused)
        .unwrap();
    let paused_tick = paused.sample.cycles as usize;
    for batch in &result.commands[paused_tick - 1..500] {
        assert_eq!(batch, &paused.sample.command[..3]);
    }
    assert!(result.commands[500][0].velocity > 0.);
    assert!((result.commands[500][0].position - paused.sample.command[0].position).abs() < 1e-6);
    assert!(result.commands[180][0].velocity > 0.);
    assert!(result.commands[650][0].velocity > 0.);
    assert!(result.commands[1000][0].velocity < 0.);
    let stopped = result
        .reports
        .iter()
        .find(|report| report.state == Execution::Stopped)
        .unwrap();
    assert!(stopped.sample.settled(3));
}

/**
 * Invalid velocity requests fault only after braking existing motion.
 */
#[test]
fn worker_invalid_target_brakes_then_reports_fault() {
    let result = run_execution(configuration(), 1000, polyline, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(2.)),
            180 => Some(Action::Start(f64::NAN)),
            _ => None,
        })
    });
    assert_eq!(
        result.outcome,
        Err(ShutdownError::Motion("INVALID_REQUEST"))
    );
    assert!(result.commands[180][0].velocity > 0.);
    assert!(
        result
            .reports
            .iter()
            .any(|r| r.state == Execution::Stopping)
    );
    assert_eq!(result.reports.last().unwrap().state, Execution::Faulted);
    assert!(result.reports.last().unwrap().sample.settled(3));
}

/**
 * Bind ownership, enforce setup compatibility, and run beside an independent axis.
 */
#[test]
fn setup_accepts_disjoint_source_and_rejects_ownership_conflicts() {
    let sample = origin();
    let source = polyline(&sample);
    assert!(source.axis_ownership(3).unwrap().indices().eq([0, 2]));
    let independent =
        crate::cycle::reactive::Reactive::new(1, 3, configuration(), &sample).unwrap();
    assert!(Composite::new(source, independent, &sample.command[..3], |_, _| true).is_ok());

    let source = polyline(&sample);
    let conflicting =
        crate::cycle::reactive::Reactive::new(0, 3, configuration(), &sample).unwrap();
    assert!(matches!(
        Composite::new(source, conflicting, &sample.command[..3], |_, _| true),
        Err(Error::Configuration)
    ));
}

/**
 * Check endpoint holds, segment selection, and no activation position jump.
 */
#[test]
fn source_keeps_endpoint_live_and_preserves_owned_and_unowned_references() {
    let sample = origin();
    let mut source = polyline(&sample);
    assert_eq!(source.path_status(), PathStatus::Initial);
    assert_eq!(source.active_segment(), 0);
    let mut live = sample;
    source.apply(Action::Start(20.), &live);
    source.prepare(&mut live, 3, configuration().cycle);
    assert!((live.command[0].position - 7.).abs() < 1e-6);
    assert!((live.command[2].position - 11.).abs() < 1e-6);
    for _ in 0..3500 {
        source.prepare(&mut live, 3, configuration().cycle);
    }
    assert_eq!(source.path_status(), PathStatus::Final);
    assert_eq!(source.active_segment(), 2);
    assert_eq!(source.status(), (Execution::Running, None));
    source.apply(Action::Start(20.), &live);
    source.prepare(&mut live, 3, configuration().cycle);
    assert_eq!(live.command[0].velocity, 0.);
    source.apply(Action::Start(-2.), &live);
    source.prepare(&mut live, 3, configuration().cycle);
    assert!(live.command[2].velocity < 0.);
    assert_eq!(live.command[1].position, INITIAL[1]);
    for _ in 0..3500 {
        source.prepare(&mut live, 3, configuration().cycle);
    }
    assert_eq!(source.path_status(), PathStatus::Initial);
    source.apply(Action::Start(-2.), &live);
    source.prepare(&mut live, 3, configuration().cycle);
    assert_eq!(live.command[0].velocity, 0.);
    source.apply(Action::Start(2.), &live);
    source.prepare(&mut live, 3, configuration().cycle);
    assert!(live.command[0].velocity > 0.);
}

/**
 * A zero target holds in Running. Stop in either direction settles in place.
 */
#[test]
fn zero_hold_and_stop_while_travelling_in_either_direction() {
    for sign in [-1., 1.] {
        let run = run_execution(configuration(), 1100, polyline, move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(2.)),
                450 => Some(Action::Start(0.)),
                700 => Some(Action::Start(sign)),
                900 => Some(Action::Stop),
                _ => None,
            })
        });
        assert_eq!(run.outcome, Ok(()));
        assert_eq!(run.commands[650], run.commands[699]);
        assert_eq!(run.commands[650][0].velocity, 0.);
        assert!(
            run.reports
                .iter()
                .any(|r| (650..700).contains(&r.sample.cycles) && r.state == Execution::Running)
        );
        let moving = run.commands[899][0];
        assert!(moving.velocity * sign > 0.);
        let rest = run
            .reports
            .iter()
            .find(|r| r.state == Execution::Stopped)
            .unwrap();
        assert!(rest.sample.settled(3));
        assert!(rest.sample.command[0].position > INITIAL[0]);
        assert!((rest.sample.command[0].position - moving.position) * sign > 0.);
    }
}

/**
 * Reverse during the final braking phase before the first corner. The
 * arriving line must be retraced without entering the next leg.
 */
#[test]
fn reverse_near_vertex() {
    let mut reversed = false;
    let run = run_execution(configuration(), 2100, polyline, move |tick, commands, _| {
        Ok(if tick == 1 {
            Some(Action::Start(20.))
        } else if !reversed && commands[2].position < 3.001 && commands[2].velocity < 0. {
            reversed = true;
            Some(Action::Start(-20.))
        } else {
            None
        })
    });
    assert_eq!(run.outcome, Ok(()));
    assert!(run.commands.iter().any(|batch| batch[2].position < 3.001));
    assert!(run.commands.iter().any(|batch| batch[2].velocity > 0.));
    for [z, _, y] in run.commands {
        assert!((z.position - 7. + (y.position - 11.) * 0.75).abs() < 1e-10);
        assert!(z.position <= 13.);
    }
}

/**
 * Reject mismatched initial references and uncertified mechanics before activation.
 */
#[test]
fn reject_misalignment_and_uncertified_mechanics() {
    for aligned in [false, true] {
        let mut sample = origin();
        if !aligned {
            sample.command[2].position += 0.1;
            sample.feedback[2].position = sample.command[2].position;
        }
        let (axes, segments, bounds) = geometry();
        assert!(matches!(
            ReactivePath::on_polyline(
                &axes,
                segments,
                &bounds,
                configuration().cycle,
                &sample,
                |_| !aligned
            ),
            Err(Error::Configuration)
        ));
    }
}

/**
 * Pause on the second segment and resume on that very segment. A fresh
 * activation after an interior stop must never snap back to the origin.
 */
#[test]
fn pause_preserves_noninitial_segment_and_stop_requires_realignment() {
    let mut sample = origin();
    let mut path = polyline(&sample);
    let period = configuration().cycle;
    path.apply(Action::Start(20.), &sample);
    for _ in 0..2000 {
        path.prepare(&mut sample, 3, period);
        if path.active_segment() == 1 && sample.command[0].position > 13.1 {
            break;
        }
    }
    assert_eq!(path.active_segment(), 1);
    for action in [Action::Pause, Action::Stop] {
        path.apply(action, &sample);
        for _ in 0..500 {
            path.prepare(&mut sample, 3, period);
            for (drive, command) in sample.feedback.iter_mut().zip(sample.command) {
                drive.position = command.position;
                drive.velocity = command.velocity;
            }
            path.settle(&sample, 3, period.as_secs_f64());
            if matches!(path.status().0, Execution::Paused | Execution::Stopped) {
                break;
            }
        }
        let held = sample.command;
        assert_eq!(path.active_segment(), 1);
        assert!(sample.settled(3));
        if path.status().0 == Execution::Paused {
            path.apply(Action::Resume, &sample);
            path.prepare(&mut sample, 3, period);
            assert_eq!(path.active_segment(), 1);
            assert!(sample.command[0].velocity > 0.);
            assert!((sample.command[0].position - held[0].position).abs() < 1e-6);
        }
    }
    assert_eq!(path.status().0, Execution::Stopped);
    let held = sample.command;
    path.apply(Action::Start(1.), &sample);
    assert_eq!(
        path.status(),
        (Execution::Faulted, Some("UNSETTLED_REFERENCE"))
    );
    assert_eq!(sample.command, held);
}
