//! Check mixed path ownership and lifecycle on a reordered machine bus.

use super::{INITIAL, limits, run_execution};
use crate::{
    Axis, Composite, DriveState, Error, Execution, MotionSource, ShutdownError,
    cycle::{
        Action, Sample,
        reactive::{Reactive, ReactivePath},
    },
};
use boundless_runtime::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, PathElement,
};
use std::f64::consts::FRAC_PI_2;

// Geometry uses Y, Z, X; the machine bus uses Z, X, Y.
const SLOTS: [usize; 3] = [2, 0, 1];

/**
 * Prepare a line, a quarter circle and a line in the requested plane.
 * The last line either uses the remaining axis or stays in the plane.
 */
fn geometry(plane: [usize; 2], future_axis: bool) -> (Vec<PathElement>, AxisKinematicLimits) {
    let space = AxisSpace::builder()
        .linear("Y")
        .linear("Z")
        .linear("X")
        .build()
        .unwrap();
    let start = SLOTS.map(|slot| INITIAL[slot]);
    let mut corner = start;
    corner[plane[0]] += 1.;
    let mut exit = start;
    exit[plane[1]] += 1.;
    let mut end = exit;
    let last = if future_axis {
        3 - plane[0] - plane[1]
    } else {
        plane[0]
    };
    end[last] += 1.;
    let position = |coordinates| space.position(coordinates).unwrap();
    let elements = vec![
        PathElement::Line(LinearPath::new(position(start), position(corner)).unwrap()),
        PathElement::Arc(CircularArc::new(position(start), plane, 1., 0., FRAC_PI_2).unwrap()),
        PathElement::Line(LinearPath::new(position(exit), position(end)).unwrap()),
    ];
    let bounds = [1., 2., 3.]
        .map(|v| AxisKinematicLimit::new(Some(v), Some(20.), None, Some(200.)).unwrap());
    (elements, AxisKinematicLimits::new(space, bounds).unwrap())
}

/**
 * Resolve and certify the union of axes used by the complete path.
 */
fn source(sample: &Sample, plane: [usize; 2], future_axis: bool) -> ReactivePath {
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let (elements, bounds) = geometry(plane, future_axis);
    let mut owned = plane.map(|i| SLOTS[i]).to_vec();
    if future_axis {
        owned.push(SLOTS[3 - plane[0] - plane[1]]);
    }
    owned.sort();
    ReactivePath::on_geometric_path(
        &axes,
        elements,
        &bounds,
        limits().cycle,
        sample,
        |mapping| mapping.indices().eq(owned.iter().copied()),
    )
    .unwrap()
}

/**
 * Supply stationary references matching the simulated machine initialization.
 */
pub(super) fn stationary() -> Sample {
    let mut sample = crate::cycle::reactive::tests::machine_sample();
    for (slot, position) in INITIAL.into_iter().enumerate() {
        sample.command[slot].position = position;
        sample.feedback[slot].position = position;
        sample.feedback[slot].state = DriveState::Enabled;
    }
    sample
}

/**
 * Reject uncertified mechanics, drift, invalid IDs and overlap on a future axis.
 */
#[test]
fn certify_and_reserve_the_entire_path() {
    let sample = stationary();
    let mut axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let (elements, bounds) = geometry([0, 1], true);
    let bind = |axes: &[Axis], sample: &Sample, certified| {
        ReactivePath::on_geometric_path(
            axes,
            elements.clone(),
            &bounds,
            limits().cycle,
            sample,
            |_| certified,
        )
    };
    assert!(matches!(
        bind(&axes, &sample, false),
        Err(Error::Configuration)
    ));
    let mut shifted = sample.clone();
    shifted.command[1].position += 0.1;
    shifted.feedback[1].position += 0.1;
    assert!(matches!(
        bind(&axes, &shifted, true),
        Err(Error::Configuration)
    ));
    let rotary = AxisSpace::builder()
        .rotary("Y")
        .linear("Z")
        .linear("X")
        .build()
        .unwrap();
    let wrong = AxisKinematicLimits::new(rotary, bounds.as_slice().to_vec()).unwrap();
    assert!(matches!(
        ReactivePath::on_geometric_path(
            &axes,
            elements.clone(),
            &wrong,
            limits().cycle,
            &sample,
            |_| true
        ),
        Err(Error::Configuration)
    ));
    let path = source(&sample, [0, 1], true);
    assert!(path.axis_ownership(3).unwrap().indices().eq([0, 1, 2]));
    let peer = Reactive::new(1, 3, limits(), &sample).unwrap();
    assert!(matches!(
        Composite::new(path, peer, &sample.command[..3], |_, _| true),
        Err(Error::Configuration)
    ));
    axes[1].id = "A".into();
    assert!(matches!(
        bind(&axes, &sample, true),
        Err(Error::Configuration)
    ));
}

/**
 * A noncontiguous plane maps into the bus and leaves the independent slot held.
 */
#[test]
fn reordered_plane_preserves_unowned_reference() {
    let run = run_execution(
        limits(),
        5000,
        |sample| source(sample, [0, 1], false),
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(2.))),
    );
    assert_eq!(run.outcome, Ok(()));
    assert!(run.commands.iter().any(|batch| batch[0].velocity > 0.));
    assert!(run.commands.iter().any(|batch| batch[2].velocity < 0.));
    for batch in run.commands {
        assert_eq!(batch[1].position, INITIAL[1]);
        assert_eq!(batch[1].velocity, 0.);
    }
}

/**
 * Pause, resume and stop or fault both children while retaining their slots.
 */
#[test]
fn independent_axis_coordinates_lifecycle_and_fault() {
    for fault in [false, true] {
        let run = run_execution(
            limits(),
            3500,
            |sample| {
                let path = source(sample, [0, 1], false);
                let peer = Reactive::new(1, 3, limits(), sample).unwrap();
                Composite::new(path, peer, &sample.command[..3], |a, b| {
                    a.indices().eq([0, 2]) && b.indices().eq([1])
                })
                .unwrap()
            },
            move |tick, _, _| {
                Ok(match tick {
                    1 => Some(Action::Start((Some(1.), Some(1.)))),
                    300 => Some(Action::Pause),
                    900 => Some(Action::Resume),
                    1600 => Some(Action::Start((Some(-1.), Some(-1.)))),
                    2300 if fault => Some(Action::Start((Some(f64::NAN), None))),
                    2300 => Some(Action::Stop),
                    _ => None,
                })
            },
        );
        let paused = run
            .reports
            .iter()
            .find(|r| r.state == Execution::Paused)
            .unwrap();
        assert!(paused.sample.settled(3));
        assert_eq!(run.commands[800], run.commands[899]);
        assert!(run.commands[1400][1].velocity > 0.);
        assert!(run.commands[2100][1].velocity < 0.);
        let terminal = run.reports.last().unwrap();
        assert!(terminal.sample.settled(3));
        if fault {
            assert_eq!(run.outcome, Err(ShutdownError::Motion("INVALID_REQUEST")));
            assert_eq!(terminal.state, Execution::Faulted);
        } else {
            assert_eq!(run.outcome, Ok(()));
            assert_eq!(terminal.state, Execution::Stopped);
        }
    }
}

/**
 * A line on X, an XY arc and a YZ arc share one fixed set of drives.
 * Z holds until the second arc and X stays at the first arc's exit.
 */
#[test]
fn later_plane_keeps_reserved_drives_stationary_until_entry() {
    let run = run_execution(
        limits(),
        6000,
        |sample| {
            let axes = ["Z", "X", "Y"].map(|id| Axis {
                id: id.into(),
                initial: 0.,
            });
            let (mut elements, bounds) = geometry([2, 0], false);
            let center = bounds
                .axis_space()
                .position(SLOTS.map(|slot| INITIAL[slot]))
                .unwrap();
            elements[2] =
                PathElement::Arc(CircularArc::new(center, [0, 1], 1., 0., FRAC_PI_2).unwrap());
            ReactivePath::on_geometric_path(
                &axes,
                elements,
                &bounds,
                limits().cycle,
                sample,
                |mapping| mapping.indices().eq([0, 1, 2]),
            )
            .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(1.))),
    );
    assert_eq!(run.outcome, Ok(()));
    let entry = run
        .commands
        .iter()
        .position(|batch| batch[0].velocity > 0.)
        .unwrap();
    assert!(
        run.commands[..entry]
            .iter()
            .all(|batch| batch[0].position == INITIAL[0])
    );
    assert!(
        run.commands[entry..]
            .iter()
            .all(|batch| batch[1].position == INITIAL[1] && batch[1].velocity == 0.)
    );
    assert!(
        run.commands[entry - 1]
            .iter()
            .all(|point| point.velocity == 0.)
    );
    assert!(run.commands[entry - 2][1].velocity < 0.);
    assert_eq!(run.commands.last().unwrap()[0].position, INITIAL[0] + 1.);
}
