//! Deterministic adversarial requests, timesteps and independent stop-envelope checks.

use std::time::Duration;

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, OnlineMotionState,
    ReactivePolyline,
};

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

fn exercise(ticks: usize) {
    let points: [[f64; 2]; 5] = [[0.3, -1.], [2.3, -1.], [2.3, 2.], [2.0, 2.], [2.0, 0.5]];
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let axis_limits = [
        AxisKinematicLimit::new(Some(4.), Some(8.), Some(8.), Some(40.)).unwrap(),
        AxisKinematicLimit::new(Some(3.), Some(10.), Some(10.), Some(50.)).unwrap(),
    ];
    let limits = AxisKinematicLimits::new(space.clone(), axis_limits).unwrap();
    let mut cumulative = vec![0.];
    for pair in points.windows(2) {
        cumulative.push(
            cumulative.last().unwrap() + (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]),
        );
    }
    let mut scalar = Vec::new();
    for pair in points.windows(2) {
        let dx = pair[1][0] - pair[0][0];
        let dy = pair[1][1] - pair[0][1];
        let length = dx.hypot(dy);
        let u = [dx / length, dy / length];
        let v = (4. / u[0].abs()).min(3. / u[1].abs());
        let a = (8. / u[0].abs()).min(10. / u[1].abs());
        let j = (40. / u[0].abs()).min(50. / u[1].abs());
        scalar.push((u, [v, a, j]));
    }
    let mut motion = ReactivePolyline::new(
        points.windows(2).map(|pair| {
            LinearPath::new(
                space.position(pair[0]).unwrap(),
                space.position(pair[1]).unwrap(),
            )
            .unwrap()
        }),
        &limits,
    )
    .unwrap();
    let mut seed = 0x347a7225a9_u64;
    for index in 0..ticks {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        let request = match index % 1600 {
            0..=399 => 20.,
            400..=799 => -20.,
            800..=820 => 0.,
            _ => 20. * (seed as i64 as f64 / i64::MAX as f64),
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
        let seconds = dt.as_secs_f64();
        let old_axes = *motion.axes().first().unwrap();
        let old_second = motion.axes()[1];
        let old = motion.state();
        let new = motion
            .tick(request, dt)
            .unwrap_or_else(|error| panic!("{index} {dt:?} {request} {error}"));
        assert!(
            new.position.is_finite() && new.velocity.is_finite() && new.acceleration.is_finite()
        );
        assert!((0.0..=*cumulative.last().unwrap()).contains(&new.position));
        let segment = motion.active_segment();
        let (u, [v, a, j]) = scalar[segment];
        let tolerance = 1e-10 * (1. + *cumulative.last().unwrap());
        assert!(new.velocity.abs() <= v + 1e-10);
        assert!(new.acceleration.abs() <= a + 1e-10);
        assert!((new.acceleration - old.acceleration).abs() <= j * seconds + 1e-9);
        assert!(
            (new.velocity - old.velocity - old.acceleration * seconds).abs()
                <= j * seconds * seconds / 2. + 1e-9
        );
        assert!(
            (new.position
                - old.position
                - seconds * (old.velocity + old.acceleration * seconds / 2.))
                .abs()
                <= j * seconds * seconds * seconds / 6. + tolerance,
            "{index} {old:?} {new:?} {dt:?} seg={segment}"
        );
        let stop = stopping_position(new, a, j);
        assert!(
            (cumulative[segment] - tolerance..=cumulative[segment + 1] + tolerance).contains(&stop),
            "{index} {new:?} stop={stop} run={}..{}",
            cumulative[segment],
            cumulative[segment + 1]
        );
        let axes = motion.axes();
        for axis in 0..2 {
            let old_axis = if axis == 0 { old_axes } else { old_second };
            let now = axes[axis];
            assert!((now.velocity - u[axis] * new.velocity).abs() < 1e-8);
            assert!((now.acceleration - u[axis] * new.acceleration).abs() < 1e-8);
            assert!(now.velocity.abs() <= axis_limits[axis].max_velocity().unwrap() + 1e-8);
            assert!(now.acceleration.abs() <= axis_limits[axis].max_acceleration().unwrap() + 1e-8);
            assert!(
                (now.acceleration - old_axis.acceleration).abs()
                    <= axis_limits[axis].max_jerk().unwrap() * seconds + 1e-7
            );
            assert!(
                (now.velocity - old_axis.velocity).abs()
                    <= axis_limits[axis].max_acceleration().unwrap() * seconds + 1e-7
            );
        }
    }
}

#[test]
fn deterministic_reversals_across_corners() {
    exercise(10_000);
}

#[test]
#[ignore = "release stress"]
fn million_deterministic_multi_segment_ticks() {
    exercise(1_000_000);
}
