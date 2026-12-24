//! Deterministic temporary-bound stress on all four reactive geometries.

#[allow(dead_code)]
#[path = "../../boundless-standard/tests/streaming_execution/heap.rs"]
mod heap;

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, OnlineMotionState,
    PathElement, ReactiveCircularPath, ReactiveGeometricPath, ReactiveLinearPath,
    ReactivePathError, ReactivePolyline,
};
use std::{f64::consts::FRAC_PI_2, time::Duration};

const PERIOD: Duration = Duration::from_millis(1);
const CYCLE: usize = 29_000;
const TOL: f64 = 2e-8;

/**
 * Independent geometry used both to program the paths and to check samples.
 */
#[derive(Clone, Copy)]
enum Shape {
    Line([f64; 2], [f64; 2]),
    Arc {
        center: [f64; 2],
        radius: f64,
        start: f64,
        sweep: f64,
    },
}

impl Shape {
    /**
     * Return the distance along this element.
     */
    fn length(self) -> f64 {
        match self {
            Self::Line(a, b) => (b[0] - a[0]).hypot(b[1] - a[1]),
            Self::Arc { radius, sweep, .. } => radius * sweep.abs(),
        }
    }

    /**
     * Evaluate position and the first two distance derivatives independently.
     */
    fn frame(self, s: f64) -> ([f64; 2], [f64; 2], [f64; 2]) {
        match self {
            Self::Line(a, b) => {
                let l = self.length();
                let t = [(b[0] - a[0]) / l, (b[1] - a[1]) / l];
                ([a[0] + s * t[0], a[1] + s * t[1]], t, [0.; 2])
            }
            Self::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let angle = start + sweep.signum() * s / radius;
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

    /**
     * Construct the corresponding public geometry.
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
}

/**
 * The four families include a protected corner and line/arc joins.
 */
fn shapes(family: usize) -> &'static [Shape] {
    const LINE: &[Shape] = &[Shape::Line([0., 0.], [12., 0.])];
    const POLY: &[Shape] = &[
        Shape::Line([0., 0.], [4., 0.]),
        Shape::Line([4., 0.], [4., 4.]),
        Shape::Line([4., 4.], [1., 4.]),
    ];
    const ARC: &[Shape] = &[Shape::Arc {
        center: [0., 8.],
        radius: 8.,
        start: -FRAC_PI_2,
        sweep: FRAC_PI_2,
    }];
    const MIXED: &[Shape] = &[
        Shape::Line([0., 0.], [4., 0.]),
        Shape::Arc {
            center: [4., 1.],
            radius: 1.,
            start: -FRAC_PI_2,
            sweep: FRAC_PI_2,
        },
        Shape::Line([5., 1.], [5., 5.]),
        Shape::Line([5., 5.], [2., 5.]),
    ];
    [LINE, POLY, ARC, MIXED][family]
}

/**
 * Dispatch the same stress operations through each inherent public API.
 */
enum Path {
    Line(ReactiveLinearPath),
    Poly(ReactivePolyline),
    Arc(ReactiveCircularPath),
    Mixed(ReactiveGeometricPath),
}

macro_rules! dispatch {
    ($self:expr, $path:ident => $operation:expr) => {
        match $self {
            Path::Line($path) => $operation,
            Path::Poly($path) => $operation,
            Path::Arc($path) => $operation,
            Path::Mixed($path) => $operation,
        }
    };
}

impl Path {
    /**
     * Prepare all storage before entering the measured interval.
     */
    fn new(family: usize) -> Self {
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
        let elements = shapes(family).iter().map(|shape| shape.element(&space));
        match family {
            0 => match elements.into_iter().next().unwrap() {
                PathElement::Line(line) => {
                    Self::Line(ReactiveLinearPath::new(line, &limits).unwrap())
                }
                _ => unreachable!(),
            },
            1 => Self::Poly(
                ReactivePolyline::new(
                    elements.map(|element| match element {
                        PathElement::Line(line) => line,
                        _ => unreachable!(),
                    }),
                    &limits,
                )
                .unwrap(),
            ),
            2 => match elements.into_iter().next().unwrap() {
                PathElement::Arc(arc) => {
                    Self::Arc(ReactiveCircularPath::new(arc, &limits).unwrap())
                }
                _ => unreachable!(),
            },
            3 => Self::Mixed(ReactiveGeometricPath::new(elements, &limits).unwrap()),
            _ => unreachable!(),
        }
    }

    /**
     * Read the scalar state.
     */
    fn state(&self) -> OnlineMotionState {
        dispatch!(self, p => p.state())
    }
    /**
     * Copy axis samples without allocating.
     */
    fn axes(&self) -> [OnlineMotionState; 3] {
        dispatch!(self, p => [p.axes()[0], p.axes()[1], p.axes()[2]])
    }
    /**
     * Read the permanent length.
     */
    fn length(&self) -> f64 {
        dispatch!(self, p => p.length().value())
    }
    /**
     * Set the temporary bound.
     */
    fn set(&mut self, s: f64) -> Result<(), ReactivePathError> {
        dispatch!(self, p => p.try_set_lower_bound(s))
    }
    /**
     * Remove the temporary bound.
     */
    fn clear(&mut self) {
        dispatch!(self, p => p.clear_lower_bound())
    }
    /**
     * Advance one logical tick.
     */
    fn tick(&mut self, request: f64) -> OnlineMotionState {
        dispatch!(self, p => p.tick(request, PERIOD).unwrap())
    }
}

/**
 * Check a rejection against all publicly observable samples.
 */
fn reject(path: &mut Path, target: f64, expected: ReactivePathError) {
    let before = (path.state(), path.axes(), path.length());
    assert_eq!(path.set(target), Err(expected));
    assert_eq!((path.state(), path.axes(), path.length()), before);
}

/**
 * Verify the independent geometry and derivative bounds for a single tick.
 */
fn check(path: &mut Path, family: usize, request: f64, lower: f64) {
    let old = path.state();
    let before = path.axes();
    let state = path.tick(request);
    assert!(
        state.position.is_finite() && state.velocity.is_finite() && state.acceleration.is_finite()
    );
    assert!(
        (lower..=path.length()).contains(&state.position),
        "{state:?}, lower={lower}"
    );
    let mut local = state.position;
    let elements = shapes(family);
    let mut shape = *elements.last().unwrap();
    for (i, element) in elements.iter().enumerate() {
        shape = *element;
        if local <= shape.length() || i + 1 == elements.len() {
            break;
        }
        local -= shape.length();
    }
    let (position, tangent, curvature) = shape.frame(local.clamp(0., shape.length()));
    let dt = PERIOD.as_secs_f64();
    let axes = path.axes();
    for i in 0..2 {
        let axis = axes[i];
        assert!(
            axis.position.is_finite() && axis.velocity.is_finite() && axis.acceleration.is_finite()
        );
        assert!((axis.position - position[i]).abs() <= TOL);
        assert!((axis.velocity - tangent[i] * state.velocity).abs() <= TOL);
        assert!(
            (axis.acceleration
                - tangent[i] * state.acceleration
                - curvature[i] * state.velocity.powi(2))
            .abs()
                <= TOL
        );
        assert!(axis.velocity.abs() <= 4. + TOL && axis.acceleration.abs() <= 8. + TOL);
        assert!((axis.acceleration - before[i].acceleration).abs() <= 40. * dt + TOL);
        assert!(
            (axis.velocity - before[i].velocity - before[i].acceleration * dt).abs()
                <= 40. * dt * dt / 2. + TOL
        );
        assert!(
            (axis.position
                - before[i].position
                - before[i].velocity * dt
                - before[i].acceleration * dt * dt / 2.)
                .abs()
                <= 40. * dt.powi(3) / 6. + TOL
        );
    }
    assert_eq!(
        (axes[2].position, axes[2].velocity, axes[2].acceleration),
        (7., 0., 0.)
    );
    assert!((state.acceleration - old.acceleration).abs() <= 40. * dt + TOL);
    assert!(
        (state.velocity - old.velocity - old.acceleration * dt).abs() <= 40. * dt * dt / 2. + TOL
    );
}

/**
 * Run complete cycles, including moving updates, rejection, holds and release.
 */
fn exercise(cycles: usize) {
    for family in 0..4 {
        let mut path = Path::new(family);
        heap::assert_heap_free(|| {
            for _ in 0..cycles {
                let mut lower = 0.;
                for phase in 0..CYCLE {
                    match phase {
                        3_000 => {
                            path.set(0.5).unwrap();
                            lower = 0.5;
                        }
                        7_000 => {
                            path.set(1.25).unwrap();
                            lower = 1.25;
                        }
                        7_100 => {
                            let state = path.state();
                            assert!(state.velocity < 0. && state.acceleration != 0.);
                            path.set(1.375).unwrap();
                            lower = 1.375;
                        }
                        7_500 => {
                            assert!(path.state().velocity < -0.1);
                            path.set(1.5).unwrap();
                            lower = 1.5;
                            let too_close = path.state().position.next_down();
                            reject(
                                &mut path,
                                too_close,
                                ReactivePathError::InfeasibleLowerBound,
                            );
                        }
                        14_000 => {
                            let state = path.state();
                            assert!((state.position - lower).abs() <= TOL);
                            assert_eq!((state.velocity, state.acceleration), (0., 0.));
                        }
                        21_000 => {
                            path.clear();
                            lower = 0.;
                        }
                        28_000 => {
                            let state = path.state();
                            assert_eq!(
                                (state.position, state.velocity, state.acceleration),
                                (0., 0., 0.)
                            );
                        }
                        _ => {}
                    }
                    if phase % 257 == 0 {
                        reject(&mut path, f64::NAN, ReactivePathError::InvalidLowerBound);
                        reject(&mut path, -1., ReactivePathError::InvalidLowerBound);
                    }
                    let request = match phase {
                        0..=6_999 | 15_000..=20_999 => 4.,
                        7_000..=14_999 | 21_000..=27_999 => -4.,
                        _ => 0.,
                    };
                    check(&mut path, family, request, lower);
                }
            }
        });
    }
}

/**
 * Exercise all path families in the normal test suite.
 */
#[test]
fn temporary_bounds_preserve_geometry_and_dynamics() {
    exercise(1);
}

/**
 * Run 1,044,000 ticks with allocation accounting enabled.
 */
#[test]
#[ignore = "release stress: more than one million ticks"]
fn million_tick_reactive_bound_stress() {
    exercise(9);
}
