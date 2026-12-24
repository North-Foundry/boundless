//! Exercise reactive circular paths through the cyclic drive worker.

use super::{INITIAL, limits, run_execution};
use crate::{
    Axis, DriveState, Execution, Limits, ShutdownError,
    cycle::{
        Action, MotionExecution, Sample,
        reactive::{PathStatus, ReactivePath},
    },
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc};
use std::{
    f64::consts::{FRAC_PI_2, TAU},
    time::Duration,
};

/**
 * Use a reordered machine and an XY arc centered at a translated point.
 */
fn geometry(sweep: f64) -> ([Axis; 3], CircularArc, AxisKinematicLimits) {
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let arc = CircularArc::new(
        space.position([-22., 11., 7.]).unwrap(),
        [0, 1],
        2.,
        0.,
        sweep,
    )
    .unwrap();
    let limit = AxisKinematicLimit::new(Some(4.), Some(8.), Some(8.), Some(40.)).unwrap();
    let limits = AxisKinematicLimits::new(space, [limit; 3]).unwrap();
    (axes, arc, limits)
}

/**
 * Use the same fixed cycle for the worker and the circular generator.
 */
fn configuration() -> Limits {
    Limits {
        cycle: Duration::from_millis(4),
        ..limits()
    }
}

/**
 * Bind the test arc to X and Y in the reordered machine batch.
 */
fn arc(sample: &Sample, sweep: f64) -> ReactivePath {
    let (axes, path, bounds) = geometry(sweep);
    ReactivePath::on_arc(
        &axes,
        path,
        &bounds,
        configuration().cycle,
        sample,
        |owned| owned.indices().eq([1, 2]),
    )
    .unwrap()
}

/**
 * Advance, retarget and reverse while preserving the circular geometry.
 */
#[test]
fn worker_advances_reverses_and_tracks_frequent_targets_on_arc() {
    let result = run_execution(
        configuration(),
        1600,
        |sample| arc(sample, 1.5 * FRAC_PI_2),
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(2.)),
                130 => Some(Action::Start(0.7)),
                250 => Some(Action::Start(-2.)),
                380 => Some(Action::Start(1.5)),
                520 => Some(Action::Start(-1.)),
                900 => Some(Action::Start(-2.)),
                1300 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(result.commands[0][0].position, INITIAL[0]);
    assert_eq!(result.commands[0][1].position, INITIAL[1]);
    assert_eq!(result.commands[0][2].position, INITIAL[2]);
    let mut positive = false;
    let mut negative = false;
    for pair in result.commands.windows(2) {
        let [z0, x0, y0] = pair[0];
        let [z1, x1, y1] = pair[1];
        assert_eq!(z0, z1);
        assert_eq!(z0.position, INITIAL[0]);
        assert_eq!(z0.velocity, 0.);
        let radius = (x0.position + 22.).hypot(y0.position - 11.);
        assert!((radius - 2.).abs() < 1e-8);
        assert!(((x1.position + 22.).hypot(y1.position - 11.) - 2.).abs() < 1e-8);
        assert!(
            (x1.position - x0.position).hypot(y1.position - y0.position)
                <= 4. * configuration().cycle.as_secs_f64() + 1e-8
        );
        let scalar_velocity = scalar_velocity(pair[0]);
        positive |= scalar_velocity > 0.;
        negative |= scalar_velocity < 0.;
    }
    assert!(positive && negative);
    assert!(result.reports.iter().any(|r| r.state == Execution::Stopped));
}

/**
 * Reach the far endpoint, retract, and confirm the worker holds both ends.
 */
#[test]
fn worker_reaches_final_endpoint_and_restarts_in_retraction() {
    let result = run_execution(
        configuration(),
        4200,
        |sample| arc(sample, FRAC_PI_2),
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(3.)),
                1800 => Some(Action::Start(-2.)),
                3000 => Some(Action::Start(2.)),
                3900 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(result.outcome, Ok(()));
    let end = result.commands[1798];
    assert!((end[1].position + 22.).abs() < 1e-7);
    assert!((end[2].position - 13.).abs() < 1e-7);
    assert_eq!(end[1].velocity, 0.);
    assert_eq!(end[2].velocity, 0.);
    assert!(result.commands[1900][1].velocity > 0.);
    assert!(result.commands[3100][2].velocity > 0.);
}

/**
 * A full turn returns to its geometric start but remains at scalar L.
 */
#[test]
fn worker_keeps_full_circle_endpoint_distinct_and_accepts_retraction() {
    let result = run_execution(
        configuration(),
        8500,
        |sample| arc(sample, TAU),
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(3.)),
                5000 => Some(Action::Start(-2.)),
                7500 => Some(Action::Start(2.)),
                _ => None,
            })
        },
    );
    assert_eq!(result.outcome, Ok(()));
    let start = result.commands[0];
    let endpoint = result.commands[4999];
    assert!((endpoint[1].position - start[1].position).abs() < 1e-7);
    assert!((endpoint[2].position - start[2].position).abs() < 1e-7);
    assert_eq!(endpoint[1].velocity, 0.);
    assert_eq!(endpoint[2].velocity, 0.);
    let mut unwrapped = 0.;
    let mut previous = 0.;
    for command in &result.commands[..5000] {
        let angle = (command[2].position - 11.).atan2(command[1].position + 22.);
        let delta =
            (angle - previous + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI;
        unwrapped += delta;
        assert!(
            unwrapped >= -1e-8,
            "the first traversal reversed prematurely"
        );
        previous = angle;
    }
    assert!(
        (unwrapped - TAU).abs() < 1e-7,
        "unwrapped travel was {unwrapped}"
    );
    assert!(
        result.commands[3000..5000]
            .iter()
            .all(|command| *command == endpoint)
    );
    assert!(
        result
            .reports
            .iter()
            .any(|r| r.state == Execution::Running && r.sample.cycles > 4500)
    );
    let retracted = result.commands[7499];
    assert!((retracted[1].position - start[1].position).abs() < 1e-7);
    assert!((retracted[2].position - start[2].position).abs() < 1e-7);
    assert_eq!(retracted[1].velocity, 0.);
    assert_eq!(retracted[2].velocity, 0.);
    let departed = result.commands[7600];
    assert!(departed[2].position > start[2].position + 1e-5);
    assert!(scalar_velocity(departed) > 0.);
}

/**
 * Pause and resume preserve the current scalar position without a snap.
 */
#[test]
fn worker_pause_resume_and_stop_preserve_continuous_references() {
    let result = run_execution(
        configuration(),
        1500,
        |sample| arc(sample, TAU),
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(2.)),
                220 => Some(Action::Pause),
                500 => Some(Action::Resume),
                900 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(result.outcome, Ok(()));
    let paused = result
        .reports
        .iter()
        .find(|r| r.state == Execution::Paused)
        .unwrap();
    let before_resume = result.commands[499];
    assert!(paused.sample.settled(3));
    assert!((before_resume[1].position - paused.sample.command[1].position).abs() < 1e-8);
    assert!((before_resume[2].position - paused.sample.command[2].position).abs() < 1e-8);
    assert!(result.commands[520][1].velocity > 0. || result.commands[520][2].velocity > 0.);
    assert!(result.reports.iter().any(|r| r.state == Execution::Stopped));
}

/**
 * A zero target brakes to rest while the worker remains Running and receptive.
 */
#[test]
fn worker_zero_target_holds_running_until_retargeted() {
    let result = run_execution(
        configuration(),
        1100,
        |sample| arc(sample, TAU),
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(2.)),
                250 => Some(Action::Start(0.)),
                550 => Some(Action::Start(-1.5)),
                800 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(result.outcome, Ok(()));
    let held = result.commands[500];
    assert_eq!(held[1].velocity, 0.);
    assert_eq!(held[2].velocity, 0.);
    assert!(
        result.commands[500..550]
            .iter()
            .all(|command| *command == held)
    );
    assert!(result.reports.iter().any(|report| {
        report.state == Execution::Running && (500..550).contains(&(report.sample.cycles as usize))
    }));
    assert!(scalar_velocity(result.commands[800]) < 0.);
    assert!(
        result
            .reports
            .iter()
            .any(|report| report.state == Execution::Stopped)
    );
}

/**
 * Request stop during forward travel and during an active retraction.
 */
#[test]
fn worker_stop_brakes_while_moving_in_both_directions() {
    for direction in [1., -1.] {
        let stop_tick = if direction > 0. { 350 } else { 700 };
        let result = run_execution(
            configuration(),
            1200,
            |sample| arc(sample, TAU),
            move |tick, _, _| {
                Ok(if tick == 1 {
                    Some(Action::Start(2.))
                } else if direction < 0. && tick == 300 {
                    Some(Action::Start(-2.))
                } else if tick == stop_tick {
                    Some(Action::Stop)
                } else {
                    None
                })
            },
        );
        assert_eq!(result.outcome, Ok(()));
        assert!(
            scalar_velocity(result.commands[stop_tick]) * direction > 0.,
            "stop request at tick {stop_tick} did not interrupt travel direction {direction}"
        );
        assert!(
            result
                .reports
                .iter()
                .any(|report| report.state == Execution::Stopped)
        );
    }
}

/**
 * Invalid targets brake to a settled fault before reporting the failure.
 */
#[test]
fn worker_invalid_target_brakes_to_a_fault() {
    let result = run_execution(
        configuration(),
        1200,
        |sample| arc(sample, FRAC_PI_2),
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(2.)),
                180 => Some(Action::Start(f64::NAN)),
                _ => None,
            })
        },
    );
    assert_eq!(
        result.outcome,
        Err(ShutdownError::Motion("INVALID_REQUEST"))
    );
    assert_eq!(result.reports.last().unwrap().state, Execution::Faulted);
    assert!(result.reports.last().unwrap().sample.settled(3));
}

/**
 * Endpoint classification follows scalar progress even for coincident full-turn points.
 */
#[test]
fn full_circle_endpoint_status_is_scalar_and_does_not_finish() {
    let mut sample = Sample::default();
    for (index, position) in INITIAL.into_iter().enumerate() {
        sample.command[index].position = position;
        sample.feedback[index].position = position;
        sample.feedback[index].state = DriveState::Enabled;
    }
    let mut source = arc(&sample, TAU);
    source.apply(Action::Start(4.), &sample);
    for _ in 0..5000 {
        source.prepare(&mut sample, 3, configuration().cycle);
    }
    assert_eq!(source.path_status(), PathStatus::Final);
    assert_eq!(source.status().0, Execution::Running);
    assert!((sample.command[1].position - INITIAL[1]).abs() < 1e-7);
    assert!((sample.command[2].position - INITIAL[2]).abs() < 1e-7);
    source.apply(Action::Start(-2.), &sample);
    source.prepare(&mut sample, 3, configuration().cycle);
    assert_eq!(source.path_status(), PathStatus::Moving);
    assert!(sample.command[1].velocity != 0. || sample.command[2].velocity != 0.);
}

/**
 * Reject a fresh run after stopping in the interior or at scalar L.
 * Only s = 0 permits reactivation, even with coincident Cartesian ends.
 */
#[test]
fn worker_restart_requires_the_initial_scalar_endpoint() {
    for (speed, stop, allowed) in [(-2., 120, true), (2., 120, false), (3., 2500, false)] {
        let run = run_execution(
            configuration(),
            stop + 650,
            |sample| arc(sample, TAU),
            move |tick, _, _| {
                Ok(if tick == 1 {
                    Some(Action::Start(speed))
                } else if tick == stop {
                    Some(Action::Stop)
                } else if tick == stop + 300 {
                    Some(Action::Start(1.))
                } else {
                    None
                })
            },
        );
        let stopped = run
            .reports
            .iter()
            .find(|r| r.state == Execution::Stopped)
            .unwrap();
        assert!(stopped.sample.settled(3));
        if allowed {
            assert_eq!(run.outcome, Ok(()));
            assert!(scalar_velocity(run.commands[stop + 300]) > 0.);
            assert!((run.commands[stop + 300][2].position - INITIAL[2]).abs() < 1e-6);
        } else {
            assert_eq!(
                run.outcome,
                Err(ShutdownError::Motion("UNSETTLED_REFERENCE"))
            );
            let terminal = run.reports.last().unwrap();
            assert_eq!(terminal.state, Execution::Faulted);
            assert_eq!(terminal.sample.command, stopped.sample.command);
            if stop == 2500 {
                assert_eq!(run.commands[stop - 1], run.commands[0]);
            }
        }
    }
}

/**
 * Project machine velocities onto the circle's positive angular tangent.
 */
fn scalar_velocity(command: [crate::Setpoint; 3]) -> f64 {
    -(command[2].position - 11.) * command[1].velocity / 2.
        + (command[1].position + 22.) * command[2].velocity / 2.
}
