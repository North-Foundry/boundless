use std::time::Duration;

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, OnlineMotionState, Path,
    ReactiveCircularPath,
};

const PERIOD: Duration = Duration::from_millis(1);
const TOLERANCE: f64 = 16. * f64::EPSILON * 7.;

/**
 * Configure all four directional derivative limits.
 */
fn limit(velocity: f64, acceleration: f64, deceleration: f64, jerk: f64) -> AxisKinematicLimit {
    AxisKinematicLimit::new(
        Some(velocity),
        Some(acceleration),
        Some(deceleration),
        Some(jerk),
    )
    .unwrap()
}

/**
 * Create the common three-dimensional Cartesian space.
 */
fn space() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap()
}

/**
 * Translate the center so each selected plane has a different origin.
 */
fn make_arc(
    axis_space: &AxisSpace,
    plane: [usize; 2],
    radius: f64,
    start_angle: f64,
    sweep: f64,
) -> CircularArc {
    CircularArc::new(
        axis_space.position([3.0, -4.0, 7.0]).unwrap(),
        plane,
        radius,
        start_angle,
        sweep,
    )
    .unwrap()
}

/**
 * Bind the geometry and the ordered limits.
 */
fn reactive(arc: CircularArc, limits: &AxisKinematicLimits) -> ReactiveCircularPath {
    ReactiveCircularPath::new(arc, limits).unwrap()
}

/**
 * Compare in absolute coordinate units at the specified scale.
 */
fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} != {expected} (tolerance {tolerance})"
    );
}

/**
 * Advance the existing reference by one logical millisecond.
 */
fn step(path: &mut ReactiveCircularPath, request: f64) -> OnlineMotionState {
    path.tick(request, PERIOD).expect("valid reactive arc tick")
}

/**
 * Hold a fixed request long enough to reach either endpoint in these fixtures.
 */
fn settle(path: &mut ReactiveCircularPath, request: f64) {
    for _ in 0..15_000 {
        step(path, request);
    }
}

/**
 * Check normalized samples independently in three planes and reversed axis order.
 */
#[test]
fn arc_sweeps_have_expected_length_and_sample_geometry_in_each_plane() {
    let axes = space();
    for (plane, start, sweep, expected_length) in [
        (
            [0, 1],
            0.0,
            std::f64::consts::FRAC_PI_2,
            5.0 * std::f64::consts::FRAC_PI_2,
        ),
        (
            [0, 2],
            0.4,
            std::f64::consts::PI,
            5.0 * std::f64::consts::PI,
        ),
        (
            [1, 2],
            -0.7,
            3.0 * std::f64::consts::FRAC_PI_2,
            7.5 * std::f64::consts::PI,
        ),
        (
            [1, 0],
            1.2,
            std::f64::consts::TAU,
            10.0 * std::f64::consts::PI,
        ),
    ] {
        let arc = make_arc(&axes, plane, 5.0, start, sweep);
        close(
            arc.length().value(),
            expected_length,
            2. * f64::EPSILON * expected_length,
        );
        let mut point = vec![0.0; axes.dimension()];
        let center = [3., -4., 7.];
        let held = 3 - plane[0] - plane[1];
        for progress in [0.0, 0.13, 0.5, 0.91, 1.0] {
            arc.sample(progress, &mut point).unwrap();
            let x = point[plane[0]] - center[plane[0]];
            let y = point[plane[1]] - center[plane[1]];
            let angle = start + progress * sweep;
            close(x.hypot(y), 5., 32. * f64::EPSILON * 7.);
            close(x, 5. * angle.cos(), 32. * f64::EPSILON * 7.);
            close(y, 5. * angle.sin(), 32. * f64::EPSILON * 7.);
            assert_eq!(point[held], center[held]);
        }
    }
}

/**
 * Compare the endpoints of oppositely oriented quarter turns.
 */
#[test]
fn clockwise_and_counterclockwise_arcs_preserve_requested_orientation() {
    let axes = space();
    let ccw = make_arc(&axes, [0, 1], 2.0, 0.0, std::f64::consts::FRAC_PI_2);
    let cw = make_arc(&axes, [0, 1], 2.0, 0.0, -std::f64::consts::FRAC_PI_2);
    let mut positive = vec![0.0; 3];
    let mut negative = vec![0.0; 3];
    ccw.sample(1.0, &mut positive).unwrap();
    cw.sample(1.0, &mut negative).unwrap();
    close(positive[0], 3.0, TOLERANCE);
    close(positive[1], -2.0, TOLERANCE);
    close(negative[0], 3.0, TOLERANCE);
    close(negative[1], -6.0, TOLERANCE);
}

/**
 * Stop inside a major arc and retrace the same path to the origin.
 */
#[test]
fn reactive_arc_advances_reverses_stops_and_restarts_on_the_same_circle() {
    let axes = space();
    let arc = make_arc(&axes, [0, 2], 10.0, 0.3, std::f64::consts::PI * 1.5);
    let limits = AxisKinematicLimits::new(
        axes,
        [
            limit(8.0, 20.0, 16.0, 100.0),
            AxisKinematicLimit::default(),
            limit(3.0, 8.0, 10.0, 40.0),
        ],
    )
    .unwrap();
    let mut path = reactive(arc, &limits);
    assert!(path.length().value() > 0.0);
    assert_eq!(path.axes().len(), 3);
    assert!(path.limits().max_velocity().unwrap() > 0.0);
    let origin = path.axes().to_vec();
    for _ in 0..120 {
        step(&mut path, 4.0);
    }
    let advanced = path.state();
    assert!(advanced.position > 0.0);
    let mut stopped = advanced;
    for _ in 0..10_000 {
        stopped = step(&mut path, 0.0);
        if stopped.velocity == 0.0 && stopped.acceleration == 0.0 {
            break;
        }
    }
    assert_eq!(stopped.velocity, 0.0);
    assert_eq!(stopped.acceleration, 0.0);
    assert!(stopped.position > 0.0);
    for _ in 0..120 {
        step(&mut path, -4.0);
    }
    assert!(path.state().position < stopped.position);
    settle(&mut path, -4.0);
    assert_eq!(path.state().position, 0.0);
    assert_eq!(path.axes(), origin);
}

/**
 * Distinguish the two stationary scalar boundaries at the same Cartesian point.
 */
#[test]
fn full_circle_endpoints_remain_distinct_in_scalar_space_and_do_not_auto_complete() {
    let axes = space();
    let arc = make_arc(&axes, [0, 1], 3.0, 0.0, std::f64::consts::TAU);
    let limits = AxisKinematicLimits::new(
        axes,
        [limit(5.0, 10.0, 10.0, 60.0); 2]
            .into_iter()
            .chain([AxisKinematicLimit::default()])
            .collect::<Vec<_>>(),
    )
    .unwrap();
    let mut path = reactive(arc, &limits);
    let start_axes = path.axes().to_vec();
    settle(&mut path, 20.0);
    close(path.state().position, path.length().value(), 0.0);
    assert_eq!(path.axes(), start_axes);
    assert_eq!(path.state().velocity, 0.0);
    assert_eq!(path.state().acceleration, 0.0);
    settle(&mut path, 20.0);
    close(path.state().position, path.length().value(), 0.0);
    settle(&mut path, -20.0);
    assert_eq!(path.state().position, 0.0);
    assert_eq!(path.axes(), start_axes);
}

/**
 * Exercise scale-dependent distance roundoff and nonzero initial phase.
 */
#[test]
fn small_and_large_radii_retain_finite_geometry_precision() {
    let axes = space();
    for radius in [1e-6, 1e9] {
        let arc = make_arc(&axes, [2, 0], radius, 0.73, -2.4);
        assert_eq!(arc.length().value(), radius * 2.4);
        let mut point = vec![0.0; 3];
        for progress in [0.0, 0.25, 0.5, 0.75, 1.0] {
            arc.sample(progress, &mut point).unwrap();
            let radial = (point[2] - 7.0).hypot(point[0] - 3.0);
            close(radial, radius, 32. * f64::EPSILON * radius.max(7.));
            assert!(point.iter().all(|coordinate| coordinate.is_finite()));
        }
    }
}

/** Preserve the initial sag even when cosine rounds to one. */
#[test]
fn translated_arc_preserves_sag_at_nonzero_start_angle() {
    let axes = space();
    for sign in [-1., 1.] {
        let arc = CircularArc::new(
            axes.position([-1e12, 0., 7.]).unwrap(),
            [0, 1],
            1e12,
            sign * 1e-9,
            sign * 1e-9,
        )
        .unwrap();
        for progress in [0., 0.5, 1.] {
            let mut point = [0.; 3];
            arc.sample(progress, &mut point).unwrap();
            let angle = sign * 1e-9 * (1. + progress);
            let half_sine = (angle / 2.).sin();
            close(point[0], -2e12 * half_sine * half_sine, 1e-20);
            close(point[1], 1e12 * angle.sin(), 1e-12);
            assert_eq!(point[2], 7.);
        }
    }
}

/**
 * Reject invalid planes, units, sweeps and missing or reordered constraints.
 */
#[test]
fn invalid_circle_inputs_and_incompatible_limits_are_rejected() {
    let axes = space();
    let center = axes.position([0.0, 0.0, 0.0]).unwrap();
    for (plane, radius, start, sweep) in [
        ([0, 0], 1.0, 0.0, 1.0),
        ([0, 3], 1.0, 0.0, 1.0),
        ([0, 1], 0.0, 0.0, 1.0),
        ([0, 1], -1.0, 0.0, 1.0),
        ([0, 1], f64::NAN, 0.0, 1.0),
        ([0, 1], 1.0, f64::INFINITY, 1.0),
        ([0, 1], 1.0, 0.0, 0.0),
        ([0, 1], 1.0, 0.0, std::f64::consts::TAU + 0.01),
        ([0, 1], 1.0, 0.0, f64::NEG_INFINITY),
    ] {
        assert!(CircularArc::new(center.clone(), plane, radius, start, sweep).is_err());
    }

    let mixed = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .rotary("A")
        .build()
        .unwrap();
    assert!(
        CircularArc::new(
            mixed.position([0.0, 0.0, 0.0]).unwrap(),
            [0, 1],
            1.0,
            0.0,
            1.0
        )
        .is_err()
    );

    let arc = make_arc(&axes, [0, 1], 2.0, 0.0, 1.0);
    let wrong = AxisSpace::builder()
        .linear("A")
        .linear("B")
        .linear("C")
        .build()
        .unwrap();
    let limits = AxisKinematicLimits::new(wrong, [limit(2.0, 2.0, 2.0, 10.0); 3]).unwrap();
    assert!(ReactiveCircularPath::new(arc.clone(), &limits).is_err());
    let missing = AxisKinematicLimits::new(axes, [AxisKinematicLimit::default(); 3]).unwrap();
    assert!(ReactiveCircularPath::new(arc, &missing).is_err());
}
