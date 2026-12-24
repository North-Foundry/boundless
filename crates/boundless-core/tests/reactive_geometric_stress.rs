//! Deterministic mixed geometry traversal and live retargeting checks.

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, PathElement,
    ReactiveGeometricPath,
};
use std::{
    f64::consts::{FRAC_PI_2, TAU},
    time::Duration,
};

const PERIOD: Duration = Duration::from_millis(1);

/**
 * Independent descriptions of the programmed geometry, in millimeters.
 */
#[derive(Clone, Copy)]
enum Geometry {
    Line([f64; 2], [f64; 2]),
    Arc {
        center: [f64; 2],
        radius: f64,
        start: f64,
        sweep: f64,
    },
}

/**
 * Include a tangent line/arc join, a full clockwise circle, a change of
 * curvature and direction, and a compatible pair of collinear lines.
 */
fn geometry() -> [Geometry; 7] {
    [
        Geometry::Line([0., 0.], [2., 0.]),
        Geometry::Arc {
            center: [2., 1.],
            radius: 1.,
            start: -FRAC_PI_2,
            sweep: FRAC_PI_2,
        },
        Geometry::Line([3., 1.], [3., 3.]),
        Geometry::Arc {
            center: [1., 3.],
            radius: 2.,
            start: 0.,
            sweep: -TAU,
        },
        Geometry::Arc {
            center: [3., 4.],
            radius: 1.,
            start: -FRAC_PI_2,
            sweep: -FRAC_PI_2,
        },
        Geometry::Line([2., 4.], [1., 4.]),
        Geometry::Line([1., 4.], [0., 4.]),
    ]
}

impl Geometry {
    /**
     * Return the scalar distance covered by this element.
     */
    fn length(self) -> f64 {
        match self {
            Self::Line(a, b) => (b[0] - a[0]).hypot(b[1] - a[1]),
            Self::Arc { radius, sweep, .. } => radius * sweep.abs(),
        }
    }

    /**
     * Build the public geometry without borrowing the reference evaluator.
     */
    fn element(self, space: &AxisSpace) -> PathElement {
        let point = |p: [f64; 2]| space.position([p[0], p[1], 7.]).unwrap();
        match self {
            Self::Line(a, b) => PathElement::Line(LinearPath::new(point(a), point(b)).unwrap()),
            Self::Arc {
                center,
                radius,
                start,
                sweep,
            } => PathElement::Arc(
                CircularArc::new(point(center), [0, 1], radius, start, sweep).unwrap(),
            ),
        }
    }

    /**
     * Evaluate position, tangent and curvature from local scalar distance.
     */
    fn frame(self, distance: f64) -> ([f64; 2], [f64; 2], [f64; 2]) {
        match self {
            Self::Line(a, b) => {
                let length = self.length();
                let t = [(b[0] - a[0]) / length, (b[1] - a[1]) / length];
                ([a[0] + distance * t[0], a[1] + distance * t[1]], t, [0.; 2])
            }
            Self::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let angle = start + sweep.signum() * distance / radius;
                let (sin, cos) = angle.sin_cos();
                let sign = sweep.signum();
                (
                    [center[0] + radius * cos, center[1] + radius * sin],
                    [-sign * sin, sign * cos],
                    [-cos / radius, -sin / radius],
                )
            }
        }
    }
}

/**
 * Construct one independent tracker for each deterministic replay.
 */
fn make_path() -> ReactiveGeometricPath {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let limit = AxisKinematicLimit::new(Some(4.), Some(8.), Some(8.), Some(40.)).unwrap();
    let limits =
        AxisKinematicLimits::new(space.clone(), [limit, limit, AxisKinematicLimit::default()])
            .unwrap();
    ReactiveGeometricPath::new(geometry().map(|g| g.element(&space)), &limits).unwrap()
}

/**
 * Check every tick against the independent geometry and axis derivative
 * bounds. At a knot either adjoining element can represent the same point.
 */
fn check_tick(path: &mut ReactiveGeometricPath, replay: &mut ReactiveGeometricPath, request: f64) {
    let previous = [path.axes()[0], path.axes()[1]];
    let old = path.state();
    let state = path.tick(request, PERIOD).unwrap();
    assert_eq!(state, replay.tick(request, PERIOD).unwrap());
    assert_eq!(path.active_element(), replay.active_element());
    assert_eq!(path.axes(), replay.axes());
    assert!(
        state.position.is_finite() && state.velocity.is_finite() && state.acceleration.is_finite()
    );
    assert!((0. ..=path.length().value()).contains(&state.position));
    let elements = geometry();
    let index = path.active_element();
    let start: f64 = elements[..index].iter().map(|g| g.length()).sum();
    let local = state.position - start;
    let tolerance = 2e-10;
    assert!((-tolerance..=elements[index].length() + tolerance).contains(&local));
    let (position, tangent, curvature) =
        elements[index].frame(local.clamp(0., elements[index].length()));
    let dt = PERIOD.as_secs_f64();
    for (i, (axis, before)) in path.axes()[..2].iter().zip(previous).enumerate() {
        assert!(
            axis.position.is_finite() && axis.velocity.is_finite() && axis.acceleration.is_finite()
        );
        assert!((axis.position - position[i]).abs() < tolerance);
        assert!((axis.velocity - tangent[i] * state.velocity).abs() < tolerance);
        assert!(
            (axis.acceleration
                - (tangent[i] * state.acceleration + curvature[i] * state.velocity.powi(2)))
            .abs()
                < tolerance
        );
        let displacement = before.velocity * dt + before.acceleration * dt * dt / 2.;
        assert!(
            (axis.position - before.position - displacement).abs()
                <= 40. * dt.powi(3) / 6. + tolerance
        );
        assert!(axis.velocity.abs() <= 4. + tolerance);
        assert!(axis.acceleration.abs() <= 8. + tolerance);
        assert!((axis.velocity - before.velocity).abs() <= 8. * dt + tolerance);
        assert!((axis.acceleration - before.acceleration).abs() <= 40. * dt + tolerance);
    }
    let stationary = path.axes()[2];
    assert_eq!(
        (
            stationary.position,
            stationary.velocity,
            stationary.acceleration
        ),
        (7., 0., 0.)
    );
    assert!((state.acceleration - old.acceleration).abs() <= 40. * dt + tolerance);
    assert!(
        (state.velocity - old.velocity - old.acceleration * dt).abs()
            <= 40. * dt * dt / 2. + tolerance
    );
}

/**
 * Run full round trips first, then vary the target frequently using a fixed
 * integer sequence. Replay each tick to check deterministic element choice.
 */
fn exercise(ticks: usize) {
    let mut path = make_path();
    let mut replay = make_path();
    let mut seed = 0x8c3c_6d21_14f0_39b7_u64;
    let mut visited = [false; 7];
    let mut reached_start = false;
    let mut reached_end = false;
    let mut previous_sign = 0.;
    let mut reversals = 0;
    for tick in 0..ticks {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        let traversal_ticks = if ticks >= 180_000 { 180_000 } else { 2_000 };
        let request = if tick < traversal_ticks {
            if (tick / 45_000).is_multiple_of(2) {
                4.
            } else {
                -4.
            }
        } else {
            match tick % 1600 {
                0..=399 => 4.,
                400..=799 => -4.,
                800..=820 => 0.,
                _ => 4. * (seed as i64 as f64 / i64::MAX as f64),
            }
        };
        check_tick(&mut path, &mut replay, request);
        visited[path.active_element()] = true;
        let state = path.state();
        if state.velocity != 0. {
            if state.velocity * previous_sign < 0. {
                reversals += 1;
            }
            previous_sign = state.velocity.signum();
        }
        reached_start |= state.position == 0. && state.velocity == 0. && state.acceleration == 0.;
        reached_end |= state.position == path.length().value()
            && state.velocity == 0.
            && state.acceleration == 0.;
    }
    if ticks >= 180_000 {
        assert!(visited.into_iter().all(|seen| seen));
        assert!(reached_start && reached_end);
        assert!(reversals > 100);
    }
}

/**
 * Run a short deterministic retarget sequence in the regular suite.
 */
#[test]
fn mixed_retargets_preserve_geometry_and_derivatives() {
    exercise(10_000);
}

/**
 * Run one million deterministic ticks in release mode.
 */
#[test]
#[ignore = "release stress: one million mixed path ticks"]
fn million_tick_mixed_geometric_stress() {
    exercise(1_000_000);
}
