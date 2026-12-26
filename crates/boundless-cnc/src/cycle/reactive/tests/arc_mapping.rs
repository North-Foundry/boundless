//! Exercise plane ownership in a three-coordinate geometry on a reordered bus.

use super::{INITIAL, limits, run_execution};
use crate::{
    Axis, Composite, DriveState, Error, Execution, MotionSource, ShutdownError,
    cycle::{
        Action, Sample,
        reactive::{Reactive, ReactivePath},
    },
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc};
use std::f64::consts::FRAC_PI_2;

const SLOTS: [usize; 3] = [1, 2, 0];

/**
 * Express a quarter turn in XYZ order, including the stationary coordinate.
 */
fn geometry(plane: [usize; 2]) -> ([Axis; 3], CircularArc, AxisKinematicLimits) {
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
    let mut center = SLOTS.map(|i| INITIAL[i]);
    center[plane[0]] -= 1.;
    let arc = CircularArc::new(space.position(center).unwrap(), plane, 1., 0., FRAC_PI_2).unwrap();
    let bounds = [1., 2., 3.]
        .map(|v| AxisKinematicLimit::new(Some(v), Some(20.), None, Some(200.)).unwrap());
    (axes, arc, AxisKinematicLimits::new(space, bounds).unwrap())
}

/**
 * Require the two resolved slots regardless of their machine order.
 */
fn source(sample: &Sample, plane: [usize; 2]) -> ReactivePath {
    let (axes, arc, bounds) = geometry(plane);
    let mut slots = plane.map(|i| SLOTS[i]);
    slots.sort();
    ReactivePath::on_arc(&axes, arc, &bounds, limits().cycle, sample, |owned| {
        owned.indices().eq(slots)
    })
    .unwrap()
}

/**
 * Check every plane, including reversed order, against machine references.
 */
#[test]
fn worker_scatter_preserves_stationary_coordinates() {
    for plane in [[0, 1], [0, 2], [1, 2], [2, 0]] {
        let [a, b] = plane.map(|i| SLOTS[i]);
        let held = 3 - a - b;
        let run = run_execution(
            limits(),
            2400,
            |sample| source(sample, plane),
            |tick, _, _| Ok((tick == 1).then_some(Action::Start(10.))),
        );
        assert_eq!(run.outcome, Ok(()));
        let end = run.commands[2399];
        assert_eq!(end[a].position, INITIAL[a] - 1.);
        assert_eq!(end[b].position, INITIAL[b] + 1.);
        for batch in run.commands {
            assert_eq!(batch[held].position, INITIAL[held]);
            assert_eq!(batch[held].velocity, 0.);
            let radial =
                (batch[a].position - INITIAL[a] + 1.).hypot(batch[b].position - INITIAL[b]);
            assert!((radial - 1.).abs() < 1e-12);
            for i in plane {
                assert!(batch[SLOTS[i]].velocity.abs() <= (i + 1) as f64);
            }
        }
    }
}

/**
 * Reject unverified mechanics, inconsistent units, unknown drives, drift
 * and overlapping assignments before activating any worker.
 */
#[test]
fn incompatible_mappings_cannot_activate() {
    let mut sample = Sample::default();
    for (i, position) in INITIAL.into_iter().enumerate() {
        sample.command[i].position = position;
        sample.feedback[i].position = position;
        sample.feedback[i].state = DriveState::Enabled;
    }
    let plane = [0, 1];
    let (mut axes, arc, bounds) = geometry(plane);
    let bind = |axes: &[Axis], bounds: &AxisKinematicLimits, sample: &Sample, certified| {
        ReactivePath::on_arc(axes, arc.clone(), bounds, limits().cycle, sample, |_| {
            certified
        })
    };
    assert!(matches!(
        bind(&axes, &bounds, &sample, false),
        Err(Error::Configuration)
    ));
    let rotary = AxisSpace::builder()
        .rotary("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let wrong = AxisKinematicLimits::new(rotary, bounds.as_slice().to_vec()).unwrap();
    assert!(matches!(
        bind(&axes, &wrong, &sample, true),
        Err(Error::Configuration)
    ));
    axes[1].id = "A".into();
    assert!(matches!(
        bind(&axes, &bounds, &sample, true),
        Err(Error::Configuration)
    ));
    for slot in 0..3 {
        let mut shifted = sample.clone();
        shifted.command[slot].position += 0.1;
        shifted.feedback[slot].position += 0.1;
        let (axes, _, _) = geometry(plane);
        assert!(matches!(
            bind(&axes, &bounds, &shifted, true),
            Err(Error::Configuration)
        ));
        let path = source(&sample, plane);
        assert!(path.axis_ownership(3).unwrap().indices().eq([1, 2]));
        let peer = Reactive::new(slot, 3, limits(), &sample).unwrap();
        let pair = Composite::new(path, peer, &sample.command[..3], |_, _| slot != 0);
        assert!(matches!(pair, Err(Error::Configuration)));
    }
}

/**
 * The nominal Z coordinate belongs to the peer throughout pause, resume,
 * an independent target reversal and coordinated stop or braking fault.
 */
#[test]
fn independent_z_keeps_its_own_dynamics_and_shares_terminal_state() {
    for fault in [false, true] {
        let run = run_execution(
            limits(),
            2100,
            |sample| {
                let path = source(sample, [0, 1]);
                let z = Reactive::new(0, 3, limits(), sample).unwrap();
                Composite::new(path, z, &sample.command[..3], |a, b| {
                    a.indices().eq([1, 2]) && b.indices().eq([0])
                })
                .unwrap()
            },
            move |tick, _, _| {
                Ok(match tick {
                    1 => Some(Action::Start((Some(0.5), Some(1.)))),
                    300 => Some(Action::Pause),
                    800 => Some(Action::Resume),
                    1100 => Some(Action::Start((None, Some(-1.)))),
                    1600 if fault => Some(Action::Start((Some(f64::NAN), None))),
                    1600 => Some(Action::Stop),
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
        assert_eq!(run.commands[750], run.commands[799]);
        assert!(run.commands[1050][0].velocity > 0.);
        let [z, x, y] = run.commands[1599];
        assert!(z.velocity < 0. && x.velocity < 0. && y.velocity > 0.);
        assert!(run.reports.iter().any(|r| r.state == Execution::Stopping));
        let terminal = run.reports.last().unwrap();
        assert!(terminal.sample.settled(3));
        assert!(terminal.sample.command[0].position < z.position);
        assert!(terminal.sample.command[2].position > y.position);
        if fault {
            assert_eq!(run.outcome, Err(ShutdownError::Motion("INVALID_REQUEST")));
            assert_eq!(terminal.state, Execution::Faulted);
        } else {
            assert_eq!(run.outcome, Ok(()));
            assert_eq!(terminal.state, Execution::Stopped);
        }
    }
}
