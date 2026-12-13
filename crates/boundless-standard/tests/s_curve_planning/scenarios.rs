use super::support::*;
use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, ExactStopLookAhead, ForwardBackwardLookAhead, SCurveMotionLaw,
    TrapezoidalProfileGenerator,
};
use std::time::Duration;

/**
 * Independently calculate each jerk-limited transition and cruise for three
 * connected feed-programmed blocks.
 */
#[test]
fn three_connected_feeds_match_independent_transition_reference() -> TestResult {
    let names = vec!["X".to_owned()];
    let axes = make_axes(&names)?;
    let limits = limits(&axes, &names, &[(100.0, 200.0, 200.0, 1_000.0)])?;
    let blocks = blocks(
        &axes,
        &[vec![0.0], vec![100.0], vec![200.0], vec![300.0]],
        &[100.0, 50.0, 80.0],
    )?;
    let law = SCurveMotionLaw;
    let planned =
        MotionPlanner::new().plan_sequence(&blocks, &limits, &law, &ForwardBackwardLookAhead)?;

    assert_eq!(planned.boundary_velocities(), &[0.0, 50.0, 50.0, 0.0]);

    let expected = [(0.0, 100.0, 50.0), (50.0, 50.0, 50.0), (50.0, 80.0, 0.0)]
        .into_iter()
        .map(|(entry, peak, exit)| {
            let up = transition_distance(entry, peak, 200.0, 1_000.0);
            let down = transition_distance(peak, exit, 200.0, 1_000.0);
            let cruise = (100.0 - up - down) / peak;
            transition_time((peak - entry).abs(), 200.0, 1_000.0)
                + transition_time((peak - exit).abs(), 200.0, 1_000.0)
                + cruise
        })
        .sum::<Scalar>();
    // Three independently rounded movement durations can add at most 3 ns.
    assert!((planned.duration().as_secs_f64() - expected).abs() <= 3.0e-9);

    // The independently computed exact-stop reference is 1.70 + 2.45 +
    // 1.85 seconds. This assertion guards the reference arithmetic itself.
    let exact_stop_reference = [100.0, 50.0, 80.0]
        .into_iter()
        .map(|peak| {
            let transition = transition_time(peak, 200.0, 1_000.0);
            let ramp_distance = transition_distance(0.0, peak, 200.0, 1_000.0);
            2.0 * transition + (100.0 - 2.0 * ramp_distance) / peak
        })
        .sum::<Scalar>();
    assert!((exact_stop_reference - 6.0).abs() <= 16.0 * Scalar::EPSILON * 6.0);
    assert!(planned.duration().as_secs_f64() < exact_stop_reference);

    let independent_reference = [
        0.7 + 0.45 + 31.25 / 100.0,
        100.0 / 50.0,
        transition_time(30.0, 200.0, 1_000.0)
            + transition_time(80.0, 200.0, 1_000.0)
            + (100.0
                - transition_distance(50.0, 80.0, 200.0, 1_000.0)
                - transition_distance(80.0, 0.0, 200.0, 1_000.0))
                / 80.0,
    ]
    .into_iter()
    .sum::<Scalar>();
    assert!((expected - independent_reference).abs() <= 32.0 * Scalar::EPSILON * 6.0);

    for movement in planned.movements() {
        let mut max_velocity: Scalar = 0.0;
        let mut max_acceleration: Scalar = 0.0;
        let mut max_jerk: Scalar = 0.0;
        for sample_index in 0..=2_000 {
            let at = movement.duration() * sample_index / 2_000;
            max_velocity = max_velocity.max(
                movement
                    .commanded_velocity_at(at)?
                    .unwrap()
                    .axis_velocities()[0]
                    .unwrap()
                    .abs(),
            );
            if let Some(acceleration) = movement.axis_acceleration_at(at)? {
                max_acceleration = max_acceleration.max(acceleration[0].abs());
            }
            if let Some(jerk) = movement.axis_jerk_at(at)? {
                max_jerk = max_jerk.max(jerk[0].abs());
            }
        }
        assert!(max_velocity <= 100.0 + roundoff(100.0));
        assert!(max_acceleration <= 200.0 + roundoff(200.0));
        assert!(max_jerk <= 1_000.0 + roundoff(1_000.0));
    }
    Ok(())
}

/**
 * A shared profile must preserve the affine XYZ line and each axis's distinct
 * physical velocity, acceleration, deceleration, and jerk limits.
 */
#[test]
fn coordinated_xyz_uses_one_profile_and_respects_projected_axis_limits() -> TestResult {
    let names = ["X", "Y", "Z"].map(str::to_owned).to_vec();
    let axes = make_axes(&names)?;
    let limits = limits(
        &axes,
        &names,
        &[
            (200.0, 300.0, 250.0, 2_000.0),
            (100.0, 80.0, 120.0, 800.0),
            (50.0, 40.0, 50.0, 400.0),
        ],
    )?;
    let blocks = blocks(&axes, &[vec![0.0; 3], vec![100.0, 50.0, 25.0]], &[1_000.0])?;
    let planned = plan(&blocks, &limits)?;
    let movement = &planned.movements()[0];
    assert_eq!(movement.duration(), planned.duration());

    let maxima = [
        (200.0, 300.0, 250.0, 2_000.0),
        (100.0, 80.0, 120.0, 800.0),
        (50.0, 40.0, 50.0, 400.0),
    ];
    let mut observed = [(0.0_f64, 0.0_f64, 0.0_f64); 3];
    for sample_index in 0..=4_000 {
        let at = movement.duration() * sample_index / 4_000;
        let position = movement.sample_at(at)?.position().clone();
        let progress = movement.progress_at(at)?;
        for axis in 0..3 {
            let coordinate = position.as_slice()[axis];
            let expected = [100.0, 50.0, 25.0][axis] * progress;
            assert!((coordinate - expected).abs() <= roundoff(expected.abs().max(1.0)));
        }
        let velocity = movement.commanded_velocity_at(at)?.unwrap();
        let acceleration = movement.axis_acceleration_at(at)?.unwrap();
        let jerk = movement.axis_jerk_at(at)?.unwrap();
        for axis in 0..3 {
            let v = velocity.axis_velocities()[axis].unwrap();
            let a = acceleration[axis];
            let j = jerk[axis];
            observed[axis].0 = observed[axis].0.max(v.abs());
            observed[axis].1 = observed[axis].1.max(a.abs());
            observed[axis].2 = observed[axis].2.max(j.abs());
            assert!(v.abs() <= maxima[axis].0 + roundoff(maxima[axis].0));
            assert!(a <= maxima[axis].1 + roundoff(maxima[axis].1));
            assert!(a >= -maxima[axis].2 - roundoff(maxima[axis].2));
            assert!(j.abs() <= maxima[axis].3 + roundoff(maxima[axis].3));
        }
    }
    let start = movement.sample_at(Duration::ZERO)?.position().clone();
    let end = movement.sample_at(movement.duration())?.position().clone();
    assert_eq!(start.as_slice(), &[0.0, 0.0, 0.0]);
    assert_eq!(end.as_slice(), &[100.0, 50.0, 25.0]);
    assert!(observed[2].0 > 0.0 && observed[2].1 > 0.0 && observed[2].2 > 0.0);
    Ok(())
}

/**
 * Compare identical feed-programmed geometry with two laws and strategies.
 * The trapezoid explicitly opts out of finite jerk.
 */
#[test]
fn three_blocks_compare_both_laws_and_strategies() -> TestResult {
    let axes = AxisSpace::builder().linear("X").build()?;
    let blocks = blocks(
        &axes,
        &[vec![0.0], vec![100.0], vec![200.0], vec![300.0]],
        &[100.0, 50.0, 80.0],
    )?;
    for (law, jerk, exact_ns, moving_ns) in [
        (
            &SCurveMotionLaw as &dyn MotionLaw,
            Some(1000.0),
            6_000_000_000,
            5_077_451_906,
        ),
        (
            &TrapezoidalProfileGenerator,
            None,
            5_400_000_000,
            4_790_625_000,
        ),
    ] {
        let axis = AxisKinematicLimit::new(Some(100.0), Some(200.0), Some(200.0), jerk)?;
        let limits = AxisKinematicLimits::new(axes.clone(), [axis])?;
        for (strategy, ns, speeds) in [
            (
                &ExactStopLookAhead as &dyn LookAheadStrategy,
                exact_ns,
                [0.0; 4],
            ),
            (&ForwardBackwardLookAhead, moving_ns, [0.0, 50.0, 50.0, 0.0]),
        ] {
            let plan = MotionPlanner::new().plan_sequence(&blocks, &limits, law, strategy)?;
            assert_eq!(plan.boundary_velocities(), speeds);
            assert_eq!(plan.duration(), Duration::from_nanos(ns));
            for movement in plan.movements() {
                for at in [Duration::ZERO, movement.duration()] {
                    if jerk.is_some() {
                        assert_eq!(movement.axis_acceleration_at(at)?.unwrap(), [0.0]);
                    } else {
                        assert!(movement.axis_jerk_at(at)?.is_none());
                    }
                }
            }
        }
    }
    Ok(())
}

/**
 * Check acceleration and braking against each axis's direction of travel.
 */
#[test]
fn negative_travel_uses_distinct_acceleration_and_deceleration_bounds() -> TestResult {
    let names = vec!["X".to_owned()];
    let axes = make_axes(&names)?;
    let limits = limits(&axes, &names, &[(30.0, 100.0, 25.0, 1_000.0)])?;
    let blocks = blocks(&axes, &[vec![200.0], vec![0.0]], &[30.0])?;
    let planned = plan(&blocks, &limits)?;
    let movement = &planned.movements()[0];
    let mut max_along_acceleration: Scalar = 0.0;
    let mut min_along_acceleration: Scalar = 0.0;
    for sample_index in 0..=256 {
        let at = movement.duration() * sample_index / 256;
        let along_travel = -movement.axis_acceleration_at(at)?.unwrap()[0];
        max_along_acceleration = max_along_acceleration.max(along_travel);
        min_along_acceleration = min_along_acceleration.min(along_travel);
        assert!(along_travel <= 100.0 + roundoff(100.0));
        assert!(along_travel >= -25.0 - roundoff(25.0));
    }
    assert!(max_along_acceleration > 0.0);
    assert!(min_along_acceleration < 0.0);
    Ok(())
}

/**
 * Preserve the profile generator's structured missing-jerk diagnostic
 * through constrained planning.
 */
#[test]
fn missing_jerk_is_reported_as_a_structured_planning_error() -> TestResult {
    let names = vec!["X".to_owned()];
    let axes = make_axes(&names)?;
    let axis_limit = AxisKinematicLimit::default()
        .with_velocity(40.0)?
        .with_acceleration(100.0)?
        .with_deceleration(100.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [axis_limit])?;
    let blocks = blocks(&axes, &[vec![0.0], vec![10.0]], &[40.0])?;
    let result = MotionPlanner::new().plan_sequence(
        &blocks,
        &limits,
        &SCurveMotionLaw,
        &ForwardBackwardLookAhead,
    );
    assert!(matches!(
        result,
        Err(PlanningError::Profile(
            ProfileError::InsufficientConstraint {
                parameter: "max_jerk"
            }
        ))
    ));
    Ok(())
}

/**
 * A direction reversal and an explicit stop both select rest, while
 * same-direction collinear blocks retain a moving junction.
 */
#[test]
fn reversals_and_mandatory_stops_have_exact_zero_speed() -> TestResult {
    let names = vec!["X".to_owned(), "Y".to_owned()];
    let axes = make_axes(&names)?;
    let axis_limit = AxisKinematicLimit::default()
        .with_velocity(100.0)?
        .with_acceleration(200.0)?
        .with_deceleration(200.0)?
        .with_jerk(1_000.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [axis_limit; 2])?;
    let mut programmed = blocks(
        &axes,
        &[
            vec![0.0, 0.0],
            vec![50.0, 0.0],
            vec![100.0, 0.0],
            vec![150.0, 0.0],
            vec![125.0, 0.0],
            vec![125.0, 50.0],
        ],
        &[80.0; 5],
    )?;
    programmed[0] = programmed[0].clone().stop_after();
    let planned = plan(&programmed, &limits)?;
    let speeds = planned.boundary_velocities();
    assert_eq!(speeds[0], 0.0);
    assert_eq!(speeds[1], 0.0, "explicit stop must remain exact");
    assert_eq!(speeds[2], 80.0, "collinear same-direction blocks continue");
    assert_eq!(speeds[3], 0.0, "reversal must stop");
    assert_eq!(speeds[4], 0.0, "right-angle junction must stop");
    let oblique = blocks(
        &axes,
        &[vec![0.0, 0.0], vec![50.0, 0.0], vec![80.0, 40.0]],
        &[80.0; 2],
    )?;
    let turn = plan(&oblique, &limits)?;
    assert_eq!(turn.boundary_velocities(), [0.0; 3]);
    assert_eq!(
        turn.movements()[1]
            .axis_acceleration_at(Duration::ZERO)?
            .unwrap(),
        [0.0; 2]
    );
    for pair in planned.movements().windows(2) {
        assert_eq!(
            pair[0].axis_acceleration_at(pair[0].duration())?.unwrap(),
            [0.0; 2]
        );
        assert_eq!(
            pair[1].axis_acceleration_at(Duration::ZERO)?.unwrap(),
            [0.0; 2]
        );
        let left_velocity = pair[0].commanded_velocity_at(pair[0].duration())?.unwrap();
        let right_velocity = pair[1].commanded_velocity_at(Duration::ZERO)?.unwrap();
        for (a, b) in left_velocity
            .axis_velocities()
            .iter()
            .zip(right_velocity.axis_velocities())
        {
            assert!((a.unwrap() - b.unwrap()).abs() <= roundoff(a.unwrap().abs().max(1.0)));
        }
    }
    Ok(())
}

/**
 * Circular blending with finite physical jerk is rejected explicitly.
 */
#[test]
fn circular_blending_with_finite_jerk_fails_explicitly() -> TestResult {
    let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
    let jerk_limit = AxisKinematicLimit::default()
        .with_velocity(100.0)?
        .with_acceleration(200.0)?
        .with_deceleration(200.0)?
        .with_jerk(1_000.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [jerk_limit; 2])?;
    let feed = FeedRate::millimeters_per_second(60.0)?;
    let points = [[0.0, 0.0], [100.0, 0.0], [100.0, 100.0]];
    let blocks = points
        .windows(2)
        .map(|pair| {
            Ok(MotionBlock::new(
                LinearPath::new(axes.position(pair[0])?, axes.position(pair[1])?)?,
                feed,
            )
            .with_path_control(PathControl::Blend {
                tolerance: PathTolerance::new(0.1).unwrap(),
            }))
        })
        .collect::<Result<Vec<_>, MotionError>>()?;
    let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    let result = MotionPlanner::new().plan_geometry(
        &geometry,
        &limits,
        &SCurveMotionLaw,
        &ForwardBackwardLookAhead,
    );
    assert!(matches!(
        result,
        Err(PlanningError::Profile(
            ProfileError::UnsupportedConstraint { parameter: "jerk" }
        ))
    ));
    Ok(())
}
