use std::{
    f64::consts::{FRAC_PI_2, PI, TAU},
    time::Duration,
};

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, OnlineMotionState,
    Path, PathElement, ReactiveCircularPath, ReactiveGeometricPath, ReactivePolyline,
};

const DT: Duration = Duration::from_millis(1);

/**
 * Prepare a plane with equal derivative limits.
 */
fn setup() -> (AxisSpace, AxisKinematicLimits) {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let limit = AxisKinematicLimit::new(Some(4.), Some(16.), None, Some(80.)).unwrap();
    let limits = AxisKinematicLimits::new(space.clone(), [limit; 2]).unwrap();
    (space, limits)
}

/**
 * Construct a line between two Cartesian points.
 */
fn line(space: &AxisSpace, a: [f64; 2], b: [f64; 2]) -> LinearPath {
    LinearPath::new(space.position(a).unwrap(), space.position(b).unwrap()).unwrap()
}

/**
 * Construct a circular element centered at the origin.
 */
fn arc(space: &AxisSpace, radius: f64, sweep: f64) -> CircularArc {
    CircularArc::new(space.position([0., 0.]).unwrap(), [0, 1], radius, 0., sweep).unwrap()
}

/**
 * Compare values in the units of the tested reference.
 */
fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} != {b} (tolerance {tol})");
}

/**
 * Check that the scalar reference has stopped.
 */
fn rest(s: OnlineMotionState) -> bool {
    s.velocity == 0. && s.acceleration == 0.
}

/**
 * Check component limits and the sampled jerk across a tick.
 */
fn dynamics(old: &[OnlineMotionState], new: &[OnlineMotionState]) {
    for (a, b) in old.iter().zip(new) {
        assert!(b.position.is_finite() && b.velocity.is_finite() && b.acceleration.is_finite());
        assert!(b.velocity.abs() <= 4. + 1e-8);
        assert!(b.acceleration.abs() <= 16. + 1e-8);
        assert!((b.acceleration - a.acceleration).abs() <= 80. * DT.as_secs_f64() + 1e-7);
        assert!((b.velocity - a.velocity).abs() <= 16. * DT.as_secs_f64() + 1e-8);
    }
}

/**
 * Stop inside an earlier collinear segment, then release the bound.
 */
#[test]
fn polyline_bound_crosses_collinear_knots_and_releases() {
    let (space, limits) = setup();
    let points = [[0., 0.], [2., 0.], [4., 0.], [6., 0.], [8., 0.]];
    let mut path =
        ReactivePolyline::new(points.windows(2).map(|p| line(&space, p[0], p[1])), &limits)
            .unwrap();
    for _ in 0..15_000 {
        if rest(path.tick(4., DT).unwrap()) && path.state().position == 8. {
            break;
        }
    }
    assert_eq!(path.state().position, 8.);
    path.try_set_lower_bound(1.25).unwrap();
    let mut old = path.axes().to_vec();
    let mut visited = [false; 4];
    for _ in 0..15_000 {
        let s = path.tick(-4., DT).unwrap();
        assert!(s.position >= 1.25);
        visited[path.active_segment()] = true;
        close(path.axes()[0].position, s.position, 1e-10);
        dynamics(&old, path.axes());
        old.copy_from_slice(path.axes());
        if s.position == 1.25 && rest(s) {
            break;
        }
    }
    assert!(visited.into_iter().all(|v| v));
    let stopped = path.state();
    assert_eq!(stopped.position, 1.25);
    assert!(path.at_lower_bound());
    for _ in 0..10 {
        assert_eq!(path.tick(-4., DT).unwrap(), stopped);
    }
    path.clear_lower_bound();
    assert!(!path.at_lower_bound());
    for _ in 0..15_000 {
        if path.tick(-4., DT).unwrap().position == 0. {
            break;
        }
    }
    assert_eq!(path.state().position, 0.);
}

/**
 * A protected corner still stops, even when the lower bound is elsewhere.
 */
#[test]
fn protected_join_and_bound_on_join() {
    let (space, limits) = setup();
    let mut path = ReactivePolyline::new(
        [
            line(&space, [0., 0.], [3., 0.]),
            line(&space, [3., 0.], [3., 3.]),
        ],
        &limits,
    )
    .unwrap();
    for _ in 0..15_000 {
        if path.tick(4., DT).unwrap().position == 6. {
            break;
        }
    }
    path.try_set_lower_bound(3.).unwrap();
    let mut old = path.axes().to_vec();
    for _ in 0..15_000 {
        let s = path.tick(-4., DT).unwrap();
        dynamics(&old, path.axes());
        old.copy_from_slice(path.axes());
        assert!(s.position >= 3.);
        if s.position == 3. && rest(s) {
            break;
        }
    }
    assert_eq!(path.state().position, 3.);
    assert!(path.axes().iter().all(|s| rest(*s)));
    path.clear_lower_bound();
    assert!(!path.at_lower_bound());
    for _ in 0..15_000 {
        if path.tick(-4., DT).unwrap().position == 0. {
            break;
        }
    }
    assert_eq!(path.state().position, 0.);
}

/**
 * Full circles distinguish the scalar endpoints and preserve curved derivatives.
 */
#[test]
fn circular_bounds_use_arc_distance_in_both_orientations() {
    let (space, limits) = setup();
    for sweep in [TAU, -TAU] {
        let radius = 2.;
        let mut path = ReactiveCircularPath::new(arc(&space, radius, sweep), &limits).unwrap();
        let length = path.length().value();
        for _ in 0..30_000 {
            let s = path.tick(4., DT).unwrap();
            if s.position == length && rest(s) {
                break;
            }
        }
        assert_eq!(path.state().position, length);
        let target = length * 0.37;
        path.try_set_lower_bound(target).unwrap();
        let mut old = path.axes().to_vec();
        for _ in 0..30_000 {
            let s = path.tick(-4., DT).unwrap();
            assert!(s.position >= target);
            let angle = sweep.signum() * s.position / radius;
            let (sin, cos) = angle.sin_cos();
            let sign = sweep.signum();
            let v = sign * s.velocity;
            let a = sign * s.acceleration;
            close(path.axes()[0].position, radius * cos, 1e-9);
            close(path.axes()[1].position, radius * sin, 1e-9);
            close(path.axes()[0].velocity, -sin * v, 1e-9);
            close(path.axes()[1].velocity, cos * v, 1e-9);
            close(
                path.axes()[0].acceleration,
                -sin * a - cos * v * v / radius,
                1e-8,
            );
            close(
                path.axes()[1].acceleration,
                cos * a - sin * v * v / radius,
                1e-8,
            );
            dynamics(&old, path.axes());
            old.copy_from_slice(path.axes());
            if s.position == target && rest(s) {
                break;
            }
        }
        assert_eq!(path.state().position, target);
        assert!(rest(path.state()));
        assert!(path.tick(4., DT).unwrap().position > target);
    }
}

/**
 * A bound in a previous line remains scalar across an arc and protected joins.
 */
#[test]
fn mixed_bound_retracts_across_blocks_and_can_be_replaced() {
    let (space, limits) = setup();
    let arc = arc(&space, 2., FRAC_PI_2);
    let mut end = [0.; 2];
    arc.sample(1., &mut end).unwrap();
    let mut path = ReactiveGeometricPath::new(
        [
            PathElement::Line(line(&space, [2., -3.], [2., 0.])),
            PathElement::Arc(arc),
            PathElement::Line(line(&space, end, [-3., 2.])),
        ],
        &limits,
    )
    .unwrap();
    let length = path.length().value();
    for _ in 0..30_000 {
        let s = path.tick(4., DT).unwrap();
        if s.position == length && rest(s) {
            break;
        }
    }
    assert_eq!(path.state().position, length);
    path.try_set_lower_bound(1.).unwrap();
    let mut visited = [false; 3];
    let mut old = path.axes().to_vec();
    for _ in 0..30_000 {
        let s = path.tick(-4., DT).unwrap();
        assert_eq!(path.at_lower_bound(), rest(s) && s.position == 1.);
        visited[path.active_element()] = true;
        dynamics(&old, path.axes());
        old.copy_from_slice(path.axes());
        assert!(s.position >= 1.);
        if s.position == 1. && rest(s) {
            break;
        }
    }
    assert!(visited.into_iter().all(|v| v));
    close(path.axes()[0].position, 2., 1e-10);
    close(path.axes()[1].position, -2., 1e-10);
    assert_eq!(path.state().position, 1.);
    for target in [0.5, 0.25, 0.] {
        path.try_set_lower_bound(target).unwrap();
        for _ in 0..15_000 {
            let s = path.tick(-4., DT).unwrap();
            assert!(s.position >= target);
            if s.position == target && rest(s) {
                break;
            }
        }
        assert_eq!(path.state().position, target);
        assert!(rest(path.state()));
    }
}

/**
 * Crossing positions do not identify the scalar bound on a self intersection.
 */
#[test]
fn crossing_uses_distance_not_cartesian_position() {
    let (space, limits) = setup();
    let points = [[0., 0.], [4., 4.], [0., 4.], [4., 0.]];
    let mut path = ReactiveGeometricPath::new(
        points
            .windows(2)
            .map(|p| PathElement::Line(line(&space, p[0], p[1]))),
        &limits,
    )
    .unwrap();
    let length = path.length().value();
    for _ in 0..30_000 {
        let s = path.tick(4., DT).unwrap();
        if s.position == length && rest(s) {
            break;
        }
    }
    let target = 6. * 2_f64.sqrt() + 4.;
    path.try_set_lower_bound(target).unwrap();
    for _ in 0..30_000 {
        let s = path.tick(-4., DT).unwrap();
        assert!(s.position >= target);
        if s.position == target && rest(s) {
            break;
        }
    }
    assert_eq!(path.state().position, target);
    assert_eq!(path.active_element(), 2);
    close(path.axes()[0].position, 2., 1e-10);
    close(path.axes()[1].position, 2., 1e-10);
}

/**
 * A short arc following a very long line retains a distinct interior bound.
 */
#[test]
fn large_offset_keeps_local_arc_bound_and_derivatives() {
    let (space, _) = setup();
    let limit = AxisKinematicLimit::new(Some(1e18), Some(1e18), None, Some(1e18)).unwrap();
    let limits = AxisKinematicLimits::new(space.clone(), [limit; 2]).unwrap();
    let offset = 2_f64.powi(53);
    let arc = CircularArc::new(
        space.position([-4., 0.]).unwrap(),
        [0, 1],
        4.,
        0.,
        FRAC_PI_2,
    )
    .unwrap();
    let mut path = ReactiveGeometricPath::new(
        [
            PathElement::Line(line(&space, [-offset, 0.], [0., 0.])),
            PathElement::Arc(arc),
        ],
        &limits,
    )
    .unwrap();
    assert!(rest(path.tick(1e17, Duration::from_secs(1)).unwrap()));
    let end = path.tick(10., Duration::from_secs(2)).unwrap();
    assert!(rest(end));
    let target = offset + 4.;
    path.try_set_lower_bound(target).unwrap();
    let stopped = path.tick(-10., Duration::from_secs(2)).unwrap();
    assert!(rest(stopped));
    assert_eq!(stopped.position, target);
    assert_eq!(path.active_element(), 1);
    close(path.axes()[0].position, -4. + 4. * 1_f64.cos(), 1e-8);
    close(path.axes()[1].position, 4. * 1_f64.sin(), 1e-8);
    path.clear_lower_bound();
    let start = path.tick(-10., Duration::from_secs(2)).unwrap();
    assert!(start.position < target);
}

/**
 * Replacing a bound in another block must remove the old restriction when
 * the new bound is later moved back across the protected arc joins.
 */
#[test]
fn replace_bound_between_arc_and_earlier_line() {
    let (space, limits) = setup();
    let arc = arc(&space, 2., FRAC_PI_2);
    let mut end = [0.; 2];
    arc.sample(1., &mut end).unwrap();
    let mut path = ReactiveGeometricPath::new(
        [
            PathElement::Line(line(&space, [2., -3.], [2., 0.])),
            PathElement::Arc(arc),
            PathElement::Line(line(&space, end, [-3., 2.])),
        ],
        &limits,
    )
    .unwrap();
    let length = path.length().value();
    for _ in 0..30_000 {
        let s = path.tick(4., DT).unwrap();
        if s.position == length && rest(s) {
            break;
        }
    }
    assert_eq!(path.state().position, length);
    path.try_set_lower_bound(1.).unwrap();
    let arc_target = 3. + PI / 2.;
    path.try_set_lower_bound(arc_target).unwrap();
    for target in [arc_target, 1.] {
        if target == 1. {
            path.try_set_lower_bound(target).unwrap();
        }
        let mut old = path.axes().to_vec();
        for _ in 0..30_000 {
            let s = path.tick(-4., DT).unwrap();
            assert!(s.position >= target);
            dynamics(&old, path.axes());
            old.copy_from_slice(path.axes());
            if s.position == target && rest(s) {
                break;
            }
        }
        assert_eq!(path.state().position, target);
        assert!(rest(path.state()));
        assert_eq!(path.active_element(), if target == 1. { 0 } else { 1 });
    }
}

/**
 * A short line after a long run uses local travel to reach the global bound.
 */
#[test]
fn polyline_bound_after_large_offset_uses_local_distance() {
    let (space, _) = setup();
    let limit = AxisKinematicLimit::new(Some(1e18), Some(1e18), None, Some(1e18)).unwrap();
    let limits = AxisKinematicLimits::new(space.clone(), [limit; 2]).unwrap();
    let offset = 2_f64.powi(53);
    let mut path = ReactivePolyline::new(
        [
            line(&space, [-offset, 0.], [0., 0.]),
            line(&space, [0., 0.], [0., 8.]),
        ],
        &limits,
    )
    .unwrap();
    assert!(rest(path.tick(1e17, Duration::from_secs(1)).unwrap()));
    assert!(rest(path.tick(10., Duration::from_secs(2)).unwrap()));
    let target = offset + 4.;
    path.try_set_lower_bound(target).unwrap();
    let stopped = path.tick(-10., Duration::from_secs(2)).unwrap();
    assert!(rest(stopped));
    assert_eq!(stopped.position, target);
    assert_eq!(path.active_segment(), 1);
    close(path.axes()[0].position, 0., 1e-10);
    close(path.axes()[1].position, 4., 1e-10);
    path.clear_lower_bound();
    let next = path.tick(-10., Duration::from_secs(2)).unwrap();
    assert!(next.position < target);
}

/**
 * Subtracting the offset and adding it back can round below the target.
 * The nearest conservative local coordinate must stay inside the domain.
 */
#[test]
fn arc_floor_rounds_toward_the_permitted_side() {
    let (space, limits) = setup();
    let offset = 0.027308947309046983;
    let target = 1.4065321418248555;
    assert!(offset + (target - offset) < target);
    let mut path = ReactiveGeometricPath::new(
        [
            PathElement::Line(line(&space, [2., -offset], [2., 0.])),
            PathElement::Arc(arc(&space, 2., FRAC_PI_2)),
        ],
        &limits,
    )
    .unwrap();
    let long = Duration::from_secs(10);
    path.tick(4., long).unwrap();
    path.tick(4., long).unwrap();
    path.try_set_lower_bound(target).unwrap();
    let state = path.tick(-4., long).unwrap();
    assert!(rest(state));
    assert!(path.at_lower_bound());
    assert!(
        (target..=target.next_up()).contains(&state.position),
        "{state:?}"
    );
}

/**
 * A short distance into a line block may be smaller than the spacing of
 * its global offset. Rebinding the published stationary distance must hold
 * the actual local reference, including its nonzero displacement.
 */
#[test]
fn mixed_current_bound_retains_sub_ulp_local_travel() {
    let (space, _) = setup();
    let limit = AxisKinematicLimit::new(Some(1e18), Some(1e18), None, Some(1e18)).unwrap();
    let limits = AxisKinematicLimits::new(space.clone(), [limit; 2]).unwrap();
    let offset = 2_f64.powi(53);
    let arc = CircularArc::new(
        space.position([-4., 0.]).unwrap(),
        [0, 1],
        4.,
        0.,
        FRAC_PI_2,
    )
    .unwrap();
    let mut end = [0.; 2];
    arc.sample(1., &mut end).unwrap();
    let mut path = ReactiveGeometricPath::new(
        [
            PathElement::Line(line(&space, [-offset, 0.], [0., 0.])),
            PathElement::Arc(arc),
            PathElement::Line(line(&space, end, [end[0], end[1] + 10.])),
        ],
        &limits,
    )
    .unwrap();
    let long = Duration::from_secs(2);
    path.tick(1e17, long).unwrap();
    path.tick(10., long).unwrap();
    path.tick(0.25, long).unwrap();
    let current = path.tick(0., long).unwrap();
    assert_eq!(path.active_element(), 2);
    assert!(rest(current));
    let axes = path.axes().to_vec();
    assert!(axes[1].position > end[1] && axes[1].position < end[1] + 1.);
    assert!(!path.at_lower_bound());
    path.try_set_lower_bound(current.position).unwrap();
    assert!(path.at_lower_bound());
    assert_eq!(path.tick(-2., long).unwrap(), current);
    assert_eq!(path.axes(), axes);
}

/**
 * A positive distance whose normalized progress underflows cannot safely
 * be substituted with zero. Preserve the old bound after the failed inverse.
 */
#[test]
fn unrepresentable_local_progress_does_not_remove_the_previous_bound() {
    use boundless_core::{OnlineMotionError, ReactivePathError};
    let (space, limits) = setup();
    let mut path = ReactivePolyline::new([line(&space, [0., 0.], [16., 0.])], &limits).unwrap();
    let long = Duration::from_secs(10);
    let at_end = path.tick(4., long).unwrap();
    path.try_set_lower_bound(6.).unwrap();
    assert_eq!(
        path.try_set_lower_bound(f64::from_bits(1)),
        Err(ReactivePathError::Tracking(
            OnlineMotionError::NumericalFailure
        ))
    );
    assert_eq!(path.state(), at_end);
    let held = path.tick(-4., long).unwrap();
    assert!(rest(held));
    assert_eq!(held.position, 6.);
}
