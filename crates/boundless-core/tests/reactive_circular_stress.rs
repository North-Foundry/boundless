//! Deterministic geometric and derivative checks for reactive circular paths.

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, ReactiveCircularPath,
};
use std::f64::consts::TAU;
use std::time::Duration;

const PERIOD: Duration = Duration::from_millis(1);
const TICKS: usize = 1_000_000;

#[derive(Clone, Copy)]
struct Scenario {
    radius: f64,
    sweep: f64,
    start: f64,
    velocity: f64,
    acceleration: f64,
    jerk: f64,
}

/**
 * Cover short, major and complete sweeps in both directions.
 */
fn scenarios() -> [Scenario; 6] {
    [
        Scenario {
            radius: 0.25,
            sweep: TAU / 4.0,
            start: 0.2,
            velocity: 2.0,
            acceleration: 5.0,
            jerk: 30.0,
        },
        Scenario {
            radius: 2.0,
            sweep: -TAU / 2.0,
            start: 1.1,
            velocity: 4.0,
            acceleration: 8.0,
            jerk: 50.0,
        },
        Scenario {
            radius: 17.0,
            sweep: TAU * 3.0 / 4.0,
            start: -0.7,
            velocity: 8.0,
            acceleration: 12.0,
            jerk: 80.0,
        },
        Scenario {
            radius: 0.01,
            sweep: TAU,
            start: 2.4,
            velocity: 0.2,
            acceleration: 0.8,
            jerk: 5.0,
        },
        Scenario {
            radius: 100.0,
            sweep: -TAU,
            start: -2.0,
            velocity: 20.0,
            acceleration: 30.0,
            jerk: 120.0,
        },
        Scenario {
            radius: 3.5,
            sweep: TAU * 5.0 / 6.0,
            start: 0.0,
            velocity: 1.5,
            acceleration: 3.0,
            jerk: 18.0,
        },
    ]
}

/**
 * Bind asymmetric limits around a stationary middle coordinate.
 */
fn make_path(scenario: Scenario) -> ReactiveCircularPath {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let center = space.position([13.0, -7.0, 2.5]).unwrap();
    let arc = CircularArc::new(
        center,
        [0, 2],
        scenario.radius,
        scenario.start,
        scenario.sweep,
    )
    .unwrap();
    // Axis limits intentionally differ. The middle axis is stationary and
    // has no bearing on the path's projected limits.
    let limits = AxisKinematicLimits::new(
        space,
        [
            AxisKinematicLimit::new(
                Some(scenario.velocity),
                Some(scenario.acceleration),
                None,
                Some(scenario.jerk),
            )
            .unwrap(),
            AxisKinematicLimit::default(),
            AxisKinematicLimit::new(
                Some(scenario.velocity * 1.3),
                Some(scenario.acceleration * 0.8),
                None,
                Some(scenario.jerk * 1.2),
            )
            .unwrap(),
        ],
    )
    .unwrap();
    ReactiveCircularPath::new(arc, &limits).unwrap()
}

/**
 * Check an independent angular parameterization and sampled drive derivatives.
 */
fn check_tick(path: &mut ReactiveCircularPath, scenario: Scenario, request: f64, index: usize) {
    let before = [path.axes()[0], path.axes()[1], path.axes()[2]];
    let state = path
        .tick(request, PERIOD)
        .unwrap_or_else(|error| panic!("tick {index}, request={request}: {error}"));
    let length = path.length().value();

    assert!(
        state.position.is_finite() && state.velocity.is_finite() && state.acceleration.is_finite()
    );
    assert!(
        (0.0..=length).contains(&state.position),
        "{state:?}, length={length}"
    );
    assert!(path.axes().iter().all(|axis| axis.position.is_finite()
        && axis.velocity.is_finite()
        && axis.acceleration.is_finite()));

    let center = [13.0, -7.0, 2.5];
    let radial = [
        path.axes()[0].position - center[0],
        path.axes()[2].position - center[2],
    ];
    let radius = radial[0].hypot(radial[1]);
    assert!(
        (radius - scenario.radius).abs() <= 32. * f64::EPSILON * scenario.radius.max(13.),
        "radius={radius}, expected={}",
        scenario.radius
    );
    let angle = scenario.start + scenario.sweep.signum() * state.position / scenario.radius;
    let tolerance = 32. * f64::EPSILON * scenario.radius.max(13.);
    assert!((radial[0] - scenario.radius * angle.cos()).abs() <= tolerance);
    assert!((radial[1] - scenario.radius * angle.sin()).abs() <= tolerance);
    assert_eq!(path.axes()[1].position, center[1]);
    assert_eq!(path.axes()[1].velocity, 0.0);
    assert_eq!(path.axes()[1].acceleration, 0.0);

    let axis_limits = [
        (scenario.velocity, scenario.acceleration, scenario.jerk),
        (f64::INFINITY, f64::INFINITY, f64::INFINITY),
        (
            scenario.velocity * 1.3,
            scenario.acceleration * 0.8,
            scenario.jerk * 1.2,
        ),
    ];
    for ((axis, previous), (max_velocity, max_acceleration, max_jerk)) in
        path.axes().iter().zip(before).zip(axis_limits)
    {
        assert!(axis.velocity.abs() <= max_velocity * (1. + 32. * f64::EPSILON));
        assert!(axis.acceleration.abs() <= max_acceleration * (1. + 32. * f64::EPSILON));
        let fd_jerk = (axis.acceleration - previous.acceleration) / PERIOD.as_secs_f64();
        assert!(
            fd_jerk.abs()
                <= max_jerk + 64. * f64::EPSILON * max_acceleration / PERIOD.as_secs_f64(),
            "finite difference jerk {fd_jerk} exceeds {max_jerk}"
        );
    }
}

/**
 * Combine complete round trips with deterministic live retargeting.
 */
fn run_stress(ticks: usize) {
    let mut random = 0x8c3a_6d21_14f0_39b7_u64;
    for scenario in scenarios() {
        let mut path = make_path(scenario);
        let expected_length = scenario.radius * scenario.sweep.abs();
        assert_eq!(path.length().value(), expected_length);
        // Long fixed-sign legs guarantee two full round trips even for
        // the 100 mm circle. The remaining ticks exercise live updates.
        let leg = (expected_length / path.limits().max_velocity().unwrap() * 1000.).ceil() as usize
            + 3000;
        let traversal = if ticks >= 4 * leg { 4 * leg } else { 0 };
        if ticks >= TICKS / 6 {
            assert!(traversal > 0);
        }
        for index in 0..traversal {
            let forward = (index / leg).is_multiple_of(2);
            let sign = if forward { 1. } else { -1. };
            check_tick(&mut path, scenario, sign * scenario.velocity, index);
            if (index + 1).is_multiple_of(leg) {
                let state = path.state();
                assert_eq!(state.position, if forward { expected_length } else { 0. });
                assert_eq!((state.velocity, state.acceleration), (0., 0.));
            }
        }
        for index in 0..ticks - traversal {
            random = random
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            let phase = index % 4096;
            let request = match phase {
                0..=49 => scenario.velocity,
                50..=549 => 0.,
                550..=1149 => scenario.velocity,
                1150..=1749 => -scenario.velocity,
                1750..=2700 => {
                    scenario.velocity
                        * ((random >> 11) as f64 / (u64::MAX >> 11) as f64 * 2.0 - 1.0)
                }
                2701..=3400 => -scenario.velocity,
                _ => scenario.velocity,
            };
            check_tick(&mut path, scenario, request, index);
            if index == 549 {
                let state = path.state();
                assert!(0. < state.position && state.position < expected_length);
                assert_eq!((state.velocity, state.acceleration), (0., 0.));
            }
        }
    }
}

/**
 * Run the abbreviated command sequence in the normal test suite.
 */
#[test]
fn deterministic_circular_retargets_preserve_geometry_and_derivatives() {
    run_stress(2_000);
}

/**
 * Exercise at least one million bounded evaluations in release mode.
 */
#[test]
#[ignore = "release stress: one million ticks across six scenarios"]
fn million_tick_circular_stress() {
    run_stress(TICKS / scenarios().len() + 1);
}
