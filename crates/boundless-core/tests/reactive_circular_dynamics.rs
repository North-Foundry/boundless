//! Independent continuous derivative envelopes and analytical circular references.

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, Path, ReactiveCircularPath,
};
use std::{f64::consts::TAU, time::Duration};

/**
 * The two drives constrain different derivatives. The lower deceleration
 * must protect both motion directions, including after a reversal.
 */
fn fixture(radius: f64, sweep: f64) -> ReactiveCircularPath {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let arc = CircularArc::new(
        space.position([0., 0.]).unwrap(),
        [0, 1],
        radius,
        0.37,
        sweep,
    )
    .unwrap();
    let limits = AxisKinematicLimits::new(
        space,
        [
            AxisKinematicLimit::new(Some(4.), Some(30.), Some(8.), Some(90.)).unwrap(),
            AxisKinematicLimit::new(Some(6.), Some(12.), None, Some(40.)).unwrap(),
        ],
    )
    .unwrap();
    ReactiveCircularPath::new(arc, &limits).unwrap()
}

/**
 * The maximum vector norms bound each component at every phase, including
 * intervals between ticks. Both signs of the jerk are covered by the sum.
 */
#[test]
fn continuous_envelope_covers_all_signed_scalar_states() {
    for exponent in -90..=90 {
        let r = 10_f64.powi(exponent);
        let caps = fixture(r, TAU).limits();
        let v = caps.max_velocity().unwrap();
        let a = caps.max_acceleration().unwrap();
        let j = caps.max_jerk().unwrap();
        assert!(v > 0. && v <= 4.);
        assert!(a > 0. && a.hypot(v * v / r) <= 8.);
        assert!(j > 0. && (j + v.powi(3) / r.powi(2)).hypot(3. * v * a / r) <= 40.);
    }
}

/**
 * Independently evaluate q', q'' and the two extrema of q''' at each
 * state. The axis jerk is affine in scalar jerk so the endpoint tests
 * include every possible subphase, even at a jerk switch.
 */
#[test]
fn signed_derivatives_during_cruise_braking_and_reversal() {
    for sense in [-1., 1.] {
        let radius = 2.;
        let mut path = fixture(radius, sense * TAU);
        let caps = path.limits();
        let max_jerk = caps.max_jerk().unwrap();
        let mut cruise = false;
        let mut accelerating = false;
        let mut braking = false;
        let mut retracting = false;
        let mut negative_request = false;
        for i in 0..8000 {
            let period = Duration::from_micros([500, 1000, 1500, 2000][i % 4]);
            let old = path.state();
            let previous = [path.axes()[0], path.axes()[1]];
            if i == 1500 {
                negative_request = true;
            }
            let state = path
                .tick(if negative_request { -10. } else { 10. }, period)
                .unwrap();
            let v = state.velocity;
            let a = state.acceleration;
            let angle = 0.37 + sense * state.position / radius;
            let (sin, cos) = angle.sin_cos();
            let radial = [cos, sin];
            let tangent = [-sense * sin, sense * cos];
            let omega = v / radius;
            let geometric = v * omega * omega;
            let cross = 3. * omega * a;
            accelerating |= v * a > 0. && cross != 0.;
            braking |= v * a < 0. && cross != 0.;
            retracting |= v < 0.;
            for k in 0..2 {
                let axis = path.axes()[k];
                let t = tangent[k];
                let n = radial[k];
                let tolerance = 64. * f64::EPSILON;
                assert!((axis.velocity - t * v).abs() <= tolerance * 4.);
                assert!((axis.acceleration - (t * a - n * v * omega)).abs() <= tolerance * 8.);
                for j in [-max_jerk, max_jerk] {
                    let jerk = t * (j - geometric) - n * cross;
                    assert!(jerk.abs() <= [90., 40.][k]);
                }
                // During cruise the scalar jerk is exactly zero. Rotating
                // the acceleration through delta produces an exact secant
                // jerk of -T(mid) v³/r² sinc(delta/2).
                if a == 0. && v != 0. && v == old.velocity && old.acceleration == 0. {
                    cruise = true;
                    let dt = period.as_secs_f64();
                    let half = sense * omega * dt * 0.5;
                    let mid = angle - half;
                    let t_mid = sense * [-mid.sin(), mid.cos()][k];
                    let expected = -t_mid * geometric * (half.sin() / half);
                    let actual = (axis.acceleration - previous[k].acceleration) / dt;
                    assert!((actual - expected).abs() < tolerance * 8. / dt);
                }
            }
        }
        assert!(accelerating && cruise && braking && retracting);
        assert_eq!(path.state().position, 0.);
        assert_eq!(path.state().velocity, 0.);
    }
}

/**
 * Recover a small local sag even when computing center plus radius times
 * cosine directly would produce zero. Also resolve the last fraction of a turn.
 */
#[test]
fn translated_short_arc_and_final_ulp() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let center = space.position([-1e12, 0.]).unwrap();
    let arc = CircularArc::new(center.clone(), [0, 1], 1e12, 0., 1e-10).unwrap();
    let mut point = [0.; 2];
    arc.sample(1., &mut point).unwrap();
    assert!((point[0] + 5e-9).abs() < 8. * f64::EPSILON * 5e-9);
    assert!((point[1] - 100.).abs() < 8. * f64::EPSILON * 100.);
    let circle = CircularArc::new(center, [0, 1], 1e12, 0., TAU).unwrap();
    let last = 1_f64.next_down();
    circle.sample(last, &mut point).unwrap();
    let expected = -1e12 * TAU * (1. - last);
    assert!((point[1] - expected).abs() <= 4. * f64::EPSILON * expected.abs());
    circle.sample(1., &mut point).unwrap();
    assert_eq!(point, [0., 0.]);
}

/**
 * Failed requests and invalid periods preserve all committed state.
 */
#[test]
fn rejected_ticks_are_transactional() {
    let mut path = fixture(1., TAU);
    let period = Duration::from_millis(1);
    let state = path.tick(1., period).unwrap();
    let axes = path.axes().to_vec();
    for (request, dt) in [
        (f64::NAN, period),
        (f64::INFINITY, period),
        (-1., Duration::ZERO),
    ] {
        assert!(path.tick(request, dt).is_err());
        assert_eq!(path.state(), state);
        assert_eq!(path.axes(), axes);
    }
}

/**
 * Start just below the angular seam and traverse a tiny clockwise arc in
 * reverse as well. A long request includes both acceleration and braking.
 */
#[test]
fn short_arcs_cross_the_angular_seam_without_wrapping_distance() {
    for sign in [-1., 1.] {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let delta = 1e-7;
        let start = if sign > 0. { TAU - delta } else { delta };
        let arc = CircularArc::new(
            space.position([0., 0.]).unwrap(),
            [0, 1],
            1e-6,
            start,
            sign * 2. * delta,
        )
        .unwrap();
        let limit = AxisKinematicLimit::new(Some(1.), Some(2.), None, Some(10.)).unwrap();
        let limits = AxisKinematicLimits::new(space, [limit; 2]).unwrap();
        let mut path = ReactiveCircularPath::new(arc, &limits).unwrap();
        let origin = path.axes().to_vec();
        assert!(sign * origin[1].position < 0.);
        let period = Duration::from_millis(1);
        let end = path.tick(1., period).unwrap();
        assert_eq!(
            (end.position, end.velocity, end.acceleration),
            (path.length().value(), 0., 0.)
        );
        assert!(sign * path.axes()[1].position > 0.);
        assert_eq!(path.tick(1., period).unwrap(), end);
        assert_eq!(path.tick(-1., period).unwrap().position, 0.);
        assert_eq!(path.axes(), origin);
    }
}
