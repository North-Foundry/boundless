//! Check stop feasibility independently of the generator's trial integration.

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, OnlineMotionState,
    ReactiveLinearPath,
};
use std::time::Duration;

/**
 * Prepare an X coordinate with a symmetric acceleration bound.
 */
fn line(length: f64, velocity: f64, acceleration: f64, jerk: f64) -> ReactiveLinearPath {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let path = LinearPath::new(
        space.position([0.]).unwrap(),
        space.position([length]).unwrap(),
    )
    .unwrap();
    let limit =
        AxisKinematicLimit::new(Some(velocity), Some(acceleration), None, Some(jerk)).unwrap();
    ReactiveLinearPath::new(path, &AxisKinematicLimits::new(space, [limit]).unwrap()).unwrap()
}

/**
 * Compute the stop along the current direction. First unwind positive
 * acceleration. A triangular brake has peak sqrt(J v + a²/2). At the
 * acceleration cap a constant brake consumes the excess velocity.
 */
fn stopping_position(state: OnlineMotionState, cap: f64, jerk: f64) -> f64 {
    let direction = state.velocity.signum();
    let mut v = state.velocity.abs();
    let mut a = direction * state.acceleration;
    let mut travel = 0.;
    if a > 0. {
        let t = a / jerk;
        travel += t * (v + a * t / 3.);
        v += a * t / 2.;
        a = 0.;
    }
    let peak = (jerk * v + a * a / 2.).sqrt().min(cap);
    if peak > 0. {
        let rise = (peak + a) / jerk;
        travel += rise * (v + rise * (a / 2. - jerk * rise / 6.));
        let at_peak = v + rise * (a - peak) / 2.;
        let release = peak / jerk;
        let hold = (at_peak / peak - release / 2.).max(0.);
        travel += hold * (at_peak - peak * hold / 2.) + peak * release * release / 6.;
    }
    state.position + direction * travel
}

/**
 * Alternate long pushes, noisy reversals, braking and tiny advances.
 * Taylor bounds hold even across a phase change or a complete reversal.
 */
fn exercise(ticks: usize) {
    let mut seed = 0x347a7225a9_u64;
    for (length, v, a, j) in [
        (0.00001, 4., 8., 40.),
        (2., 3., 10., 50.),
        (30., 8., 2., 60.),
        (0.25, 100., 500., 1000.),
    ] {
        let mut path = line(length, v, a, j);
        for index in 0..ticks {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            let request = match index % 1600 {
                0..=399 => v,
                400..=799 => -v,
                800..=820 => 0.,
                _ => v * (seed as i64 as f64 / i64::MAX as f64),
            };
            let dt = Duration::from_nanos(
                [
                    1,
                    1500,
                    130_000,
                    1_000_000,
                    5_000_000,
                    27_000_000,
                    250_000_000,
                ][(seed >> 40) as usize % 7],
            );
            let h = dt.as_secs_f64();
            let old = path.state();
            let new = path
                .tick(request, dt)
                .unwrap_or_else(|e| panic!("{index} {dt:?} {request} {path:?} {e}"));
            let tol = 1e-12 * length;
            assert!((0.0..=length).contains(&new.position));
            assert!(new.velocity.abs() <= v && new.acceleration.abs() <= a);
            assert!((new.acceleration - old.acceleration).abs() <= j * h + 1e-12 * a);
            assert!(
                (new.velocity - old.velocity - old.acceleration * h).abs()
                    <= j * h * h / 2. + 1e-12 * v
            );
            assert!(
                (new.position - old.position - h * (old.velocity + old.acceleration * h / 2.))
                    .abs()
                    <= j * h * h * h / 6. + tol,
                "{index} {old:?} {new:?} {dt:?}"
            );
            let stop = stopping_position(new, a, j);
            assert!(
                (-tol..=length + tol).contains(&stop),
                "{index} {new:?} stop={stop} L={length}"
            );
        }
    }
}

/**
 * Include both saturated and triangular braking and periods from 1 ns up.
 */
#[test]
fn variable_timestep_stop_envelope() {
    exercise(10_000);
}

/**
 * Exercise one million deterministic requests with independent checks.
 */
#[test]
#[ignore = "release stress"]
fn million_retargets() {
    exercise(250_000);
}

/**
 * A single long tick may contain acceleration, braking and a stationary hold.
 */
#[test]
fn short_lines_and_long_ticks() {
    for length in [1e-15, 1e-9, 0.1, 1., 1000.] {
        let mut path = line(length, 4., 8., 40.);
        for target in [4., -4.] {
            let state = path.tick(target, Duration::MAX).unwrap();
            assert_eq!(state.position, if target > 0. { length } else { 0. });
            assert_eq!((state.velocity, state.acceleration), (0., 0.));
        }
    }
}

/**
 * Brake to rest away from an endpoint. A reverse tick can spend its
 * remaining time accelerating after the same intervening stop.
 */
#[test]
fn interior_stop_and_reversal_with_leftover_time() {
    let mut path = line(100., 4., 8., 40.);
    path.tick(4., Duration::from_secs(3)).unwrap();
    let mut stop = path.clone();
    let stationary = stop.tick(0., Duration::from_secs(1)).unwrap();
    assert_eq!((stationary.velocity, stationary.acceleration), (0., 0.));
    assert!((stationary.position - 12.).abs() < 1e-12);
    assert_eq!(stop.tick(0., Duration::from_secs(3)).unwrap(), stationary);
    let reversed = path.tick(-4., Duration::from_secs(1)).unwrap();
    assert!(reversed.velocity < 0.);
    assert!(reversed.position < stationary.position);
    let split = stop.tick(-4., Duration::from_millis(300)).unwrap();
    assert!((reversed.position - split.position).abs() < 1e-12);
    assert!((reversed.velocity - split.velocity).abs() < 1e-12);
    assert!((reversed.acceleration - split.acceleration).abs() < 1e-12);
}

/**
 * Mixed signs in a wider homogeneous rotary space must share one progress.
 */
#[test]
fn many_rotary_axes_follow_the_same_distance() {
    let mut axes = AxisSpace::builder();
    for i in 0..16 {
        axes = axes.rotary(format!("A{i}"));
    }
    let space = axes.build().unwrap();
    let end = std::array::from_fn::<_, 16, _>(|i| i as f64 - 7.);
    let line = LinearPath::new(
        space.position([0.; 16]).unwrap(),
        space.position(end).unwrap(),
    )
    .unwrap();
    let limit = AxisKinematicLimit::new(Some(10.), Some(30.), None, Some(90.)).unwrap();
    let limits = AxisKinematicLimits::new(space, [limit; 16]).unwrap();
    let mut path = ReactiveLinearPath::new(line, &limits).unwrap();
    for _ in 0..2000 {
        let state = path.tick(100., Duration::from_millis(1)).unwrap();
        for (axis, delta) in path.axes().iter().zip(end) {
            let ratio = delta / path.length().value();
            assert!((axis.position - ratio * state.position).abs() < 1e-12);
            assert_eq!(axis.velocity, ratio * state.velocity);
            assert_eq!(axis.acceleration, ratio * state.acceleration);
            assert!(axis.velocity.abs() <= 10. && axis.acceleration.abs() <= 30.);
        }
    }
    assert_eq!(path.state().position, path.length().value());
}
