//! Fixed XY travel with increasing collinear subdivision.

use crate::{
    Axis, CycleScheduler, CycleTiming, DriveState,
    cycle::{
        Action, MotionExecution, Sample,
        reactive::{PathStatus, ReactivePath},
    },
    reactive_circular_path_workload::{END, LIMITS, RETRACT, REVERSE, axes, run_path},
};
use boundless_runtime::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, PathElement,
};
use std::f64::consts::FRAC_PI_2;

pub const COUNTS: [usize; 4] = [10, 100, 1000, 10000];
pub const RADIUS: f64 = 0.03125;

/**
 * Keep the two protected joins and the physical envelope fixed.
 */
pub(crate) fn geometry(count: usize) -> (impl Iterator<Item = PathElement>, AxisKinematicLimits) {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let point = |x, y| space.position([x, y]).unwrap();
    let line = |start, end| PathElement::Line(LinearPath::new(start, end).unwrap());
    let tail = [
        PathElement::Arc(
            CircularArc::new(point(RADIUS, RADIUS), [0, 1], RADIUS, -FRAC_PI_2, FRAC_PI_2).unwrap(),
        ),
        line(point(2. * RADIUS, RADIUS), point(2. * RADIUS, 4. * RADIUS)),
    ];
    let limit = AxisKinematicLimit::new(
        Some(LIMITS.velocity),
        Some(LIMITS.acceleration),
        None,
        Some(LIMITS.jerk),
    )
    .unwrap();
    let limits = AxisKinematicLimits::new(space.clone(), [limit; 2]).unwrap();
    let parts = (0..count - 2)
        .map(move |i| {
            let x = |i: usize| {
                space
                    .position([RADIUS * i as f64 / (count - 2) as f64, 0.])
                    .unwrap()
            };
            line(x(i), x(i + 1))
        })
        .chain(tail);
    (parts, limits)
}

/**
 * Bind the same prepared geometry used in the isolated tracker measurement.
 */
pub(crate) fn source(count: usize, axes: &[Axis], sample: &Sample) -> ReactivePath {
    let (parts, limits) = geometry(count);
    ReactivePath::on_geometric_path(axes, parts, &limits, LIMITS.cycle, sample, |owned| {
        owned.indices().eq([0, 1])
    })
    .unwrap()
}

/**
 * Select preparation ticks before timing. A protected arrival is still
 * on the incoming element and the very next tick must move on the next.
 */
pub fn phases(count: usize) -> [usize; 8] {
    let mut sample = Sample::default();
    for drive in &mut sample.feedback[..3] {
        drive.state = DriveState::Enabled;
    }
    let mut path = source(count, &axes(), &sample);
    let mut indices = [0; 8];
    let mut previous = 0.;
    let cruise = LIMITS.velocity - 1e-10;
    for tick in 1..=END {
        match tick {
            1 | REVERSE => path.apply(Action::Start(1.), &sample),
            RETRACT => path.apply(Action::Start(-1.), &sample),
            _ => {}
        }
        path.prepare(&mut sample, 3, LIMITS.cycle);
        let [x, y, ..] = sample.command;
        let speed = x.velocity.hypot(y.velocity);
        let element = path.active_segment();
        if tick < RETRACT {
            if speed >= cruise && element < count - 2 {
                indices[0] = tick;
            }
            if previous >= cruise && speed < cruise && indices[1] == 0 {
                indices[1] = tick;
            }
            if previous > 0. && speed == 0. && path.path_status() == PathStatus::Interior {
                let slot = if element == count - 3 {
                    2
                } else {
                    assert_eq!(element, count - 2);
                    5
                };
                indices[slot] = tick;
            }
            if indices[2] != 0 && tick == indices[2] + 1 {
                assert!(element == count - 2 && speed > 0.);
                indices[3] = tick;
            }
            if element == count - 2 && speed >= cruise {
                indices[4] = tick;
            }
            if indices[5] != 0 && tick == indices[5] + 1 {
                assert!(element == count - 1 && speed > 0.);
                indices[6] = tick;
            }
        }
        if tick == RETRACT - 1 || tick == END {
            assert_eq!(path.path_status(), PathStatus::Final);
        }
        if tick == REVERSE {
            assert!(y.velocity < 0.);
        }
        if tick > REVERSE && y.velocity > 0. && indices[7] == 0 {
            indices[7] = tick;
        }
        previous = speed;
    }
    assert!(
        indices[0] >= 2 && indices.windows(2).all(|p| p[0] < p[1]),
        "{indices:?}"
    );
    indices
}

/**
 * Drive the actual worker with the same command sequence as preflight.
 */
pub fn trial(
    count: usize,
    composed: bool,
    scheduler: impl CycleScheduler,
    observe: impl FnMut(CycleTiming),
) {
    run_path(
        |axes, sample| source(count, axes, sample),
        composed,
        scheduler,
        observe,
    );
}

/**
 * Subdivision must preserve the timed events.
 */
#[test]
fn matched_mixed_phases() {
    let reference = phases(COUNTS[0]);
    for count in &COUNTS[1..] {
        assert_eq!(phases(*count), reference);
    }
}
