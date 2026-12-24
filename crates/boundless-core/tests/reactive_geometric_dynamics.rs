//! Analytical checks for mixed path derivatives and junction braking.

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, PathElement,
    ReactiveGeometricPath,
};
use std::{f64::consts::FRAC_PI_2, time::Duration};

const PERIOD: Duration = Duration::from_millis(1);

/**
 * Prepare equal axis bounds for the reference paths.
 */
fn limits(space: &AxisSpace) -> AxisKinematicLimits {
    let limit = AxisKinematicLimit::new(Some(4.), Some(8.), Some(8.), Some(40.)).unwrap();
    AxisKinematicLimits::new(space.clone(), [limit; 2]).unwrap()
}

/**
 * Construct a line in the supplied coordinate space.
 */
fn line(space: &AxisSpace, start: [f64; 2], end: [f64; 2]) -> LinearPath {
    LinearPath::new(space.position(start).unwrap(), space.position(end).unwrap()).unwrap()
}

/**
 * Join a horizontal line, a tangent quarter circle, and a vertical line.
 * Both joins have matching tangents and discontinuous curvature.
 */
fn tangent_path() -> ReactiveGeometricPath {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let arc = CircularArc::new(
        space.position([0., 2.]).unwrap(),
        [0, 1],
        2.,
        -FRAC_PI_2,
        FRAC_PI_2,
    )
    .unwrap();
    ReactiveGeometricPath::new(
        [
            PathElement::Line(line(&space, [-2., 0.], [0., 0.])),
            PathElement::Arc(arc),
            PathElement::Line(line(&space, [2., 2.], [2., 4.])),
        ],
        &limits(&space),
    )
    .unwrap()
}

/**
 * Check position and both time derivatives against q(s), q'(s), q''(s).
 */
fn check_tangent_geometry(path: &ReactiveGeometricPath) {
    let state = path.state();
    let s = state.position;
    let v = state.velocity;
    let a = state.acceleration;
    let (position, tangent, curvature) = match path.active_element() {
        0 => ([-2. + s, 0.], [1., 0.], [0., 0.]),
        1 => {
            let angle = -FRAC_PI_2 + (s - 2.) / 2.;
            let (sin, cos) = angle.sin_cos();
            (
                [2. * cos, 2. + 2. * sin],
                [-sin, cos],
                [-cos / 2., -sin / 2.],
            )
        }
        2 => ([2., 2. + (s - 2. - FRAC_PI_2 * 2.)], [0., 1.], [0., 0.]),
        index => panic!("unexpected element {index}"),
    };
    for (index, axis) in path.axes().iter().enumerate() {
        assert!((axis.position - position[index]).abs() < 2e-12);
        assert!((axis.velocity - tangent[index] * v).abs() < 2e-12);
        assert!(
            (axis.acceleration - (tangent[index] * a + curvature[index] * v * v)).abs() < 2e-12
        );
        assert!(axis.velocity.abs() <= 4. + 1e-10);
        assert!(axis.acceleration.abs() <= 8. + 1e-10);
    }
}

/**
 * Tangency alone cannot carry nonzero speed through a curvature jump: the
 * arc would immediately acquire v²/r normal acceleration. Check the actual
 * arriving state, then departure, in both directions at both joins.
 */
#[test]
fn tangent_joins_stop_before_centripetal_acceleration_changes() {
    let mut path = tangent_path();
    let joins = [2., 2. + FRAC_PI_2 * 2.];
    for (request, index, position) in [
        (4., 0, joins[0]),
        (4., 1, joins[1]),
        (4., 2, path.length().value()),
        (-4., 2, joins[1]),
        (-4., 1, joins[0]),
        (-4., 0, 0.),
    ] {
        // A long period must stop at the first protected boundary and
        // discard the remaining time rather than entering the next element.
        let state = path.tick(request, Duration::from_secs(30)).unwrap();
        assert_eq!(
            (state.position, state.velocity, state.acceleration),
            (position, 0., 0.)
        );
        assert_eq!(path.active_element(), index);
        check_tangent_geometry(&path);
        for axis in path.axes() {
            assert_eq!((axis.velocity, axis.acceleration), (0., 0.));
        }
    }
}

/**
 * Sample the complete forward and reverse traversal. The analytical chain
 * rule checks centripetal acceleration, while secants check sampled jerk
 * and acceleration across braking, joins and reversals.
 */
#[test]
fn mixed_derivatives_and_braking_are_bounded_in_both_directions() {
    let mut path = tangent_path();
    let mut visited = [[false; 3]; 2];
    let mut saw_normal_acceleration = false;
    for tick in 0..30_000 {
        let forward = tick < 15_000;
        let before = [path.axes()[0], path.axes()[1]];
        let old = path.state();
        let state = path.tick(if forward { 4. } else { -4. }, PERIOD).unwrap();
        visited[usize::from(!forward)][path.active_element()] = true;
        check_tangent_geometry(&path);
        if path.active_element() == 1 && state.velocity.abs() > 0.1 {
            saw_normal_acceleration = true;
        }
        let dt = PERIOD.as_secs_f64();
        for (axis, previous) in path.axes().iter().zip(before) {
            assert!((axis.velocity - previous.velocity).abs() <= 8. * dt + 1e-9);
            assert!((axis.acceleration - previous.acceleration).abs() <= 40. * dt + 1e-8);
        }
        // Bounded scalar jerk implies the integral Taylor remainder bounds.
        assert!((state.acceleration - old.acceleration).abs() <= 40. * dt + 1e-8);
        assert!(
            (state.velocity - old.velocity - old.acceleration * dt).abs()
                <= 40. * dt * dt / 2. + 1e-9
        );
    }
    assert!(visited.into_iter().flatten().all(|seen| seen));
    assert!(saw_normal_acceleration);
    assert_eq!(
        (
            path.state().position,
            path.state().velocity,
            path.state().acceleration
        ),
        (0., 0., 0.)
    );
}

/**
 * On an arc at constant scalar speed, the rotating normal acceleration
 * produces geometric jerk. Its exact interval average is the midpoint
 * tangent times -v³/r², multiplied by the angular sinc factor.
 */
#[test]
fn circular_cruise_matches_geometric_jerk() {
    let mut path = tangent_path();
    let mut checked = 0;
    for _ in 0..15_000 {
        let old = path.state();
        let previous = [path.axes()[0], path.axes()[1]];
        let old_element = path.active_element();
        let state = path.tick(4., PERIOD).unwrap();
        if old_element != 1
            || path.active_element() != 1
            || state.velocity == 0.
            || state.velocity != old.velocity
            || state.acceleration != 0.
            || old.acceleration != 0.
        {
            continue;
        }
        let dt = PERIOD.as_secs_f64();
        let midpoint_angle = -FRAC_PI_2 + ((state.position + old.position) / 2. - 2.) / 2.;
        let tangent = [-midpoint_angle.sin(), midpoint_angle.cos()];
        let half_angle = state.velocity * dt / 4.;
        let magnitude = -state.velocity.powi(3) / 4. * (half_angle.sin() / half_angle);
        for (i, before) in previous.iter().enumerate() {
            let jerk = (path.axes()[i].acceleration - before.acceleration) / dt;
            assert!((jerk - tangent[i] * magnitude).abs() < 1e-10);
        }
        checked += 1;
    }
    assert!(checked > 0);
}
