//! Exercise mixed geometric paths through the actual cyclic worker.

use super::{INITIAL, limits, run_execution};
use crate::{
    Axis, Execution, Limits, Setpoint, ShutdownError,
    cycle::{Action, Sample, reactive::ReactivePath},
};
use boundless_runtime::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, PathElement,
    ReactiveGeometricPath,
};
use std::{
    f64::consts::{FRAC_PI_2, TAU},
    time::Duration,
};

/**
 * Use a reordered machine and a fixed period shared with the tracker.
 */
pub(super) fn configuration() -> Limits {
    Limits {
        cycle: Duration::from_millis(4),
        ..limits()
    }
}

/**
 * Prepare connected lines and a quarter circle in the geometric space.
 */
pub(super) fn geometry() -> (Vec<PathElement>, AxisKinematicLimits) {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let line = |a, b| {
        PathElement::Line(
            LinearPath::new(space.position(a).unwrap(), space.position(b).unwrap()).unwrap(),
        )
    };
    let arc = CircularArc::new(
        space.position([-22., 14., 7.]).unwrap(),
        [0, 1],
        2.,
        0.,
        FRAC_PI_2,
    )
    .unwrap();
    let elements = vec![
        line([-20., 11., 7.], [-20., 12., 7.]),
        line([-20., 12., 7.], [-20., 14., 7.]),
        PathElement::Arc(arc),
        line([-22., 16., 7.], [-25., 16., 7.]),
    ];
    let limit = AxisKinematicLimit::new(Some(4.), Some(8.), Some(8.), Some(40.)).unwrap();
    (
        elements,
        AxisKinematicLimits::new(space, [limit; 3]).unwrap(),
    )
}

/**
 * Bind the complete mixed path to the worker's machine order.
 */
pub(super) fn source(sample: &Sample) -> ReactivePath {
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let (elements, bounds) = geometry();
    ReactivePath::on_geometric_path(
        &axes,
        elements,
        &bounds,
        configuration().cycle,
        sample,
        |owned| owned.indices().eq([1, 2]),
    )
    .unwrap()
}

/**
 * Compare the machine batch with geometric references in space order.
 */
pub(super) fn compare(commands: &[Setpoint], axes: &[boundless_runtime::OnlineMotionState]) {
    assert_eq!(commands[0].position, INITIAL[0]);
    assert_eq!(commands[0].velocity, 0.);
    for (command, axis) in [commands[1], commands[2]].iter().zip(axes) {
        assert!((command.position - axis.position).abs() < 1e-9);
        assert!((command.velocity - axis.velocity).abs() < 1e-9);
    }
    assert_eq!(axes[2].position, INITIAL[0]);
}

/**
 * Traverse all elements in both directions, retargeting at joins and inside
 * the line and arc. Check every exchanged command against the core tracker.
 */
#[test]
fn worker_matches_tracker_across_joins_and_reversals() {
    let (elements, bounds) = geometry();
    let mut reference = ReactiveGeometricPath::new(elements, &bounds).unwrap();
    let mut target = 0.;
    let mut phase = 0;
    let result = run_execution(configuration(), 16000, source, move |tick, command, _| {
        if tick == 1 {
            target = 3.;
            return Ok(Some(Action::Start(target)));
        }
        let state = reference.tick(target, configuration().cycle).unwrap();
        compare(command, reference.axes());
        let next = match phase {
            0 if state.position == 3. && state.velocity == 0. => {
                phase = 1;
                Some(-3.)
            }
            1 if state.position == 0. && state.velocity == 0. => {
                phase = 2;
                Some(3.)
            }
            2 if state.position > 4. && reference.active_element() == 2 => {
                phase = 3;
                Some(-2.)
            }
            3 if state.velocity < 0. => {
                phase = 4;
                Some(3.)
            }
            4 if state.position == reference.length().value() && state.velocity == 0. => {
                phase = 5;
                Some(-3.)
            }
            5 if state.position == 0. && state.velocity == 0. => {
                phase = 6;
                Some(1.)
            }
            6 if state.position > 0.5 => {
                phase = 7;
                Some(0.)
            }
            _ => None,
        };
        if let Some(value) = next {
            target = value;
            Ok(Some(Action::Start(value)))
        } else {
            assert!(tick < 15000 || phase == 7, "scenario did not finish");
            Ok(None)
        }
    });
    assert_eq!(result.outcome, Ok(()));
    assert!(result.reports.iter().any(|r| r.state == Execution::Running));
    let end = result.commands.last().unwrap();
    assert_eq!(end[1].velocity, 0.);
    assert_eq!(end[2].velocity, 0.);
}

/**
 * A command prepared after exchange N is visible on the bus at N + 1.
 */
fn first_join() -> usize {
    let (elements, bounds) = geometry();
    let mut path = ReactiveGeometricPath::new(elements, &bounds).unwrap();
    (2..1000)
        .find(|_| {
            let state = path.tick(3., configuration().cycle).unwrap();
            state.position == 3. && state.velocity == 0. && state.acceleration == 0.
        })
        .unwrap()
}

/**
 * Pause and resume on a line, on an arc, and at a protected join.
 */
#[test]
fn worker_pause_resume_preserves_mixed_path_progress() {
    let join = first_join();
    for pause_at in [100, join, join + 110] {
        let result = run_execution(configuration(), 2400, source, move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(3.)),
                t if t == pause_at => Some(Action::Pause),
                t if t == pause_at + 400 => Some(Action::Resume),
                2100 => Some(Action::Stop),
                _ => None,
            })
        });
        assert_eq!(result.outcome, Ok(()));
        let paused = result
            .reports
            .iter()
            .find(|r| r.state == Execution::Paused)
            .unwrap();
        assert!(paused.sample.settled(3));
        let held = result.commands[pause_at + 399];
        assert_eq!(held[1].position, paused.sample.command[1].position);
        assert_eq!(held[2].position, paused.sample.command[2].position);
        assert!(
            result.commands[pause_at + 300..pause_at + 400]
                .iter()
                .all(|c| *c == held)
        );
        assert!(
            result.commands[pause_at + 430..pause_at + 500]
                .iter()
                .any(|c| c[1].velocity != 0. || c[2].velocity != 0.)
        );
        assert!(result.reports.iter().any(|r| r.state == Execution::Stopped));
    }
}

/**
 * Invalid live requests brake to a fault; stopping in either direction
 * permits a new run only at the original scalar endpoint.
 */
#[test]
fn worker_fault_and_restart_follow_scalar_lifecycle() {
    let join = first_join();
    let invalid = run_execution(configuration(), 1200, source, move |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(3.)),
            t if t == join => Some(Action::Start(f64::NAN)),
            _ => None,
        })
    });
    assert_eq!(
        invalid.outcome,
        Err(ShutdownError::Motion("INVALID_REQUEST"))
    );
    assert!(invalid.reports.last().unwrap().sample.settled(3));

    for allowed in [false, true] {
        let result = run_execution(configuration(), 4700, source, move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(3.)),
                200 if !allowed => Some(Action::Stop),
                1700 if allowed => Some(Action::Start(-3.)),
                3500 if allowed => Some(Action::Stop),
                3800 => Some(Action::Start(3.)),
                _ => None,
            })
        });
        if allowed {
            assert_eq!(result.outcome, Ok(()));
            assert!(result.commands[1850][1].velocity > 0.);
            assert_eq!(result.commands[3700][2].position, INITIAL[2]);
            assert_eq!(&result.commands[..800], &result.commands[3799..4599]);
        } else {
            assert_eq!(
                result.outcome,
                Err(ShutdownError::Motion("UNSETTLED_REFERENCE"))
            );
            let stopped = result
                .reports
                .iter()
                .find(|r| r.state == Execution::Stopped)
                .unwrap();
            assert_eq!(
                result.reports.last().unwrap().sample.command,
                stopped.sample.command
            );
        }
    }
}

/**
 * Prepare a full turn followed by a crossing, closed sequence.
 */
fn closed_geometry() -> (Vec<PathElement>, AxisKinematicLimits) {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let circle = CircularArc::new(
        space.position([-22., 11., 7.]).unwrap(),
        [0, 1],
        2.,
        0.,
        TAU,
    )
    .unwrap();
    let points = [
        [-20., 11., 7.],
        [-16., 15., 7.],
        [-20., 15., 7.],
        [-16., 11., 7.],
        [-20., 11., 7.],
    ];
    let mut elements = vec![PathElement::Arc(circle)];
    elements.extend(points.windows(2).map(|p| {
        PathElement::Line(
            LinearPath::new(space.position(p[0]).unwrap(), space.position(p[1]).unwrap()).unwrap(),
        )
    }));
    let limit = AxisKinematicLimit::new(Some(4.), Some(8.), Some(8.), Some(40.)).unwrap();
    (
        elements,
        AxisKinematicLimits::new(space, [limit; 3]).unwrap(),
    )
}

/**
 * Coincident positions at a full turn, crossing and closed endpoint do not
 * wrap the worker. Reverse only after the final scalar endpoint is reached.
 */
#[test]
fn worker_traverses_closed_crossing_path_without_wrapping() {
    let (elements, bounds) = closed_geometry();
    let mut reference = ReactiveGeometricPath::new(elements, &bounds).unwrap();
    let mut target = 3.;
    let mut saw_circle = false;
    let mut saw_end = false;
    let mut saw_return = false;
    let result = run_execution(
        configuration(),
        18000,
        |sample| {
            let axes = ["Z", "X", "Y"].map(|id| Axis {
                id: id.into(),
                initial: 0.,
            });
            let (elements, bounds) = closed_geometry();
            ReactivePath::on_geometric_path(
                &axes,
                elements,
                &bounds,
                configuration().cycle,
                sample,
                |owned| owned.indices().eq([1, 2]),
            )
            .unwrap()
        },
        move |tick, command, _| {
            if tick == 1 {
                return Ok(Some(Action::Start(target)));
            }
            let state = reference.tick(target, configuration().cycle).unwrap();
            compare(command, reference.axes());
            if reference.active_element() == 0 && state.position > 12. && !saw_circle {
                saw_circle = true;
            }
            if state.position == reference.length().value() && !saw_end {
                assert!(saw_circle);
                saw_end = true;
                target = -3.;
                return Ok(Some(Action::Start(target)));
            }
            if saw_end && state.position == 0. && !saw_return {
                saw_return = true;
                target = 1.;
                return Ok(Some(Action::Start(target)));
            }
            assert!(tick < 17500 || saw_return, "closed path did not retrace");
            Ok(None)
        },
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(result.reports.iter().any(|r| r.state == Execution::Running));
}

/**
 * Reverse while still moving on the first line and stop during retraction.
 */
#[test]
fn stop_on_reverse_line() {
    let result = run_execution(configuration(), 900, source, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(3.)),
            190 => Some(Action::Start(-2.)),
            410 => Some(Action::Stop),
            _ => None,
        })
    });
    assert_eq!(result.outcome, Ok(()));
    assert!(result.commands[409][2].velocity < 0.);
    let terminal = result.reports.last().unwrap();
    assert_eq!(terminal.state, Execution::Stopped);
    assert!(terminal.sample.settled(3));
    assert!(terminal.sample.command[2].position > INITIAL[2]);
}
