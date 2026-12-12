use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{
    ExactStopLookAhead, ForwardBackwardLookAhead, TrapezoidalProfileGenerator,
};

/**
 * Build a one-axis machine with the requested physical acceleration limits.
 */
fn machine(
    acceleration: Scalar,
    deceleration: Scalar,
) -> Result<(AxisSpace, AxisKinematicLimits), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(1_000.0)?
                .with_acceleration(acceleration)?
                .with_deceleration(deceleration)?,
        )
        .build()?;
    Ok((axes, limits))
}

/**
 * Construct connected feed blocks along the positive X direction.
 */
fn blocks(
    axes: &AxisSpace,
    lengths: &[Scalar],
    feeds: &[Scalar],
) -> Result<Vec<MotionBlock>, Box<dyn std::error::Error>> {
    assert_eq!(lengths.len(), feeds.len());
    let mut position = 0.0;
    let mut result = Vec::with_capacity(lengths.len());
    for (&length, &feed) in lengths.iter().zip(feeds) {
        let start = axes.position([position])?;
        position += length;
        let target = axes.position([position])?;
        result.push(MotionBlock::new(
            LinearPath::new(start, target)?,
            FeedRate::millimeters_per_second(feed)?,
        ));
    }
    Ok(result)
}

/**
 * Plan a supplied connected block sequence with the standard trapezoidal law.
 */
fn plan(
    blocks: &[MotionBlock],
    limits: &AxisKinematicLimits,
    strategy: &dyn LookAheadStrategy,
) -> Result<MotionPlan, PlanningError> {
    MotionPlanner::new().plan_sequence(blocks, limits, &TrapezoidalProfileGenerator, strategy)
}

/**
 * Compare durations with a small allowance for whole-nanosecond rounding.
 */
fn assert_duration_seconds(duration: Duration, expected: Scalar) {
    assert!((duration.as_secs_f64() - expected).abs() <= 2.0e-9);
}

/**
 * Check every emitted profile sample against its physical path velocity.
 */
fn assert_physical_derivatives(plan: &MotionPlan, lengths: &[Scalar]) {
    for (movement, &length) in plan.movements().iter().zip(lengths) {
        for sample_index in 0..=100 {
            let elapsed = movement.duration() * sample_index / 100;
            let sample = movement.sample_at(elapsed).unwrap();
            let normalized_speed = sample.profile_sample().velocity().unwrap();
            let physical_speed = sample.commanded_velocity().unwrap().axis_velocities()[0].unwrap();
            let tolerance = 2.0e-10 * length.max(1.0);
            assert!((physical_speed - length * normalized_speed).abs() <= tolerance);
        }
    }
}

/**
 * Reproduce the analytical three-block reference and contrast it with stops.
 */
#[test]
fn analytical_reference_uses_shared_velocity_and_shorter_duration()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = machine(200.0, 200.0)?;
    let blocks = blocks(&axes, &[100.0; 3], &[100.0, 50.0, 80.0])?;
    let coordinated = plan(&blocks, &limits, &ForwardBackwardLookAhead)?;
    let exact_stops = plan(&blocks, &limits, &ExactStopLookAhead)?;

    assert_eq!(coordinated.boundary_velocities(), &[0.0, 50.0, 50.0, 0.0]);
    assert_duration_seconds(coordinated.duration(), 4.790625);
    assert_duration_seconds(exact_stops.duration(), 5.4);
    assert!(coordinated.duration() < exact_stops.duration());
    assert_physical_derivatives(&coordinated, &[100.0; 3]);
    Ok(())
}

/**
 * Ensure the last movement loses speed before its endpoint and reaches rest.
 */
#[test]
fn final_movement_brakes_before_its_endpoint() -> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = machine(200.0, 200.0)?;
    let blocks = blocks(&axes, &[100.0; 3], &[100.0, 50.0, 80.0])?;
    let plan = plan(&blocks, &limits, &ForwardBackwardLookAhead)?;
    let last = plan.movements().last().unwrap();
    let earlier = last.duration() * 4 / 5;
    let later = last.duration() * 9 / 10;
    let earlier_speed = last
        .commanded_velocity_at(earlier)?
        .unwrap()
        .axis_velocities()[0]
        .unwrap();
    let later_speed = last
        .commanded_velocity_at(later)?
        .unwrap()
        .axis_velocities()[0]
        .unwrap();
    let final_speed = last
        .commanded_velocity_at(last.duration())?
        .unwrap()
        .axis_velocities()[0]
        .unwrap();

    assert!(later_speed < earlier_speed);
    assert_eq!(final_speed, 0.0);
    Ok(())
}

/**
 * Cover empty, singleton, pair, and requested feed ordering sequences.
 */
#[test]
fn sequence_shapes_and_feed_orderings_are_handled() -> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = machine(200.0, 200.0)?;
    assert!(matches!(
        plan(&[], &limits, &ForwardBackwardLookAhead),
        Err(PlanningError::EmptySequence)
    ));

    let one = blocks(&axes, &[100.0], &[60.0])?;
    let one_plan = plan(&one, &limits, &ForwardBackwardLookAhead)?;
    assert_eq!(one_plan.boundary_velocities(), &[0.0, 0.0]);
    assert_duration_seconds(one_plan.duration(), 1.966666667);

    let two = blocks(&axes, &[100.0; 2], &[40.0, 70.0])?;
    assert_eq!(
        plan(&two, &limits, &ForwardBackwardLookAhead)?.boundary_velocities(),
        &[0.0, 40.0, 0.0]
    );

    for feeds in [
        [20.0, 40.0, 60.0, 80.0],
        [80.0, 60.0, 40.0, 20.0],
        [20.0, 80.0, 30.0, 70.0],
    ] {
        let sequence = blocks(&axes, &[100.0; 4], &feeds)?;
        let planned = plan(&sequence, &limits, &ForwardBackwardLookAhead)?;
        assert_eq!(planned.boundary_velocities()[0], 0.0);
        assert_eq!(*planned.boundary_velocities().last().unwrap(), 0.0);
        for (index, speed) in planned
            .boundary_velocities()
            .iter()
            .enumerate()
            .skip(1)
            .take(3)
        {
            assert!(*speed <= feeds[index - 1].min(feeds[index]) + 1.0e-10);
        }
    }
    Ok(())
}

/**
 * Stop at explicitly marked boundaries while continuing elsewhere.
 */
#[test]
fn stop_after_forces_a_mandatory_zero_speed() -> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = machine(200.0, 200.0)?;
    let mut blocks = blocks(&axes, &[100.0; 3], &[80.0; 3])?;
    blocks[0] = blocks[0].clone().stop_after();
    let plan = plan(&blocks, &limits, &ForwardBackwardLookAhead)?;
    assert_eq!(plan.boundary_velocities(), &[0.0, 0.0, 80.0, 0.0]);
    Ok(())
}

/**
 * Verify both propagation directions across a run of short feed blocks.
 */
#[test]
fn short_blocks_propagate_limits_from_both_ends() -> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = machine(200.0, 200.0)?;
    let short_chain = blocks(&axes, &[1.0; 4], &[100.0; 4])?;
    let short_plan = plan(&short_chain, &limits, &ForwardBackwardLookAhead)?;
    let speeds = short_plan.boundary_velocities();
    let represented_time =
        (2.0 / (20.0 + 800.0_f64.sqrt()) * 1_000_000_000.0).ceil() / 1_000_000_000.0;
    let quantized_middle_speed = 20.0 + (400.0 * (1.0 - 20.0 * represented_time)).sqrt();

    assert_eq!(speeds[0], 0.0);
    assert_eq!(speeds[4], 0.0);
    assert!((speeds[1] - 20.0).abs() <= 1.0e-10);
    assert!((speeds[2] - quantized_middle_speed).abs() <= 1.0e-9);
    assert!(speeds[2] <= 800.0_f64.sqrt());
    assert!((speeds[3] - 20.0).abs() <= 1.0e-10);

    let braking_chain = blocks(&axes, &[100.0, 1.0, 1.0, 1.0], &[100.0, 100.0, 100.0, 10.0])?;
    let braking_plan = plan(&braking_chain, &limits, &ForwardBackwardLookAhead)?;
    let first = &braking_plan.movements()[0];
    let speed_at_start = first
        .commanded_velocity_at(Duration::ZERO)?
        .unwrap()
        .axis_velocities()[0]
        .unwrap();
    let speed_before_joint = first
        .commanded_velocity_at(first.duration() * 9 / 10)?
        .unwrap()
        .axis_velocities()[0]
        .unwrap();
    let speed_at_joint = first
        .commanded_velocity_at(first.duration())?
        .unwrap()
        .axis_velocities()[0]
        .unwrap();
    assert!(speed_before_joint > speed_at_start);
    assert!(speed_at_joint < speed_before_joint);
    Ok(())
}

/**
 * Use a fixed pseudo-random stream to check feed caps, stops, finite timing,
 * and profile derivative bounds across varied lengths and feed transitions.
 */
#[test]
fn deterministic_varied_sequences_preserve_planning_invariants()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = machine(200.0, 200.0)?;
    let mut state = 0x5eed_cafe_u64;
    for case_index in 0..64 {
        let count = 1 + case_index % 9;
        let mut lengths = Vec::with_capacity(count);
        let mut feeds = Vec::with_capacity(count);
        for _ in 0..count {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            lengths.push(0.25 + (state % 20_000) as Scalar / 1_000.0);
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            feeds.push(1.0 + (state % 10_000) as Scalar / 100.0);
        }
        let blocks = blocks(&axes, &lengths, &feeds)?;
        let planned = plan(&blocks, &limits, &ForwardBackwardLookAhead)?;
        assert_eq!(planned.movements().len(), count);
        assert_eq!(planned.boundary_velocities().len(), count + 1);
        assert_eq!(planned.boundary_velocities()[0], 0.0);
        assert_eq!(*planned.boundary_velocities().last().unwrap(), 0.0);
        assert!(planned.duration() > Duration::ZERO);
        assert!(planned.end_times().windows(2).all(|pair| pair[0] < pair[1]));
        for (index, speed) in planned.boundary_velocities().iter().enumerate() {
            let cap = if index == 0 || index == count {
                0.0
            } else {
                feeds[index - 1].min(feeds[index])
            };
            assert!(*speed <= cap + 1.0e-9);
        }
        assert_physical_derivatives(&planned, &lengths);
        for (index, movement) in planned.movements().iter().enumerate() {
            for sample_index in 0..=100 {
                let elapsed = movement.duration() * sample_index / 100;
                let sample = movement.sample_at(elapsed)?;
                let physical_velocity =
                    sample.commanded_velocity().unwrap().axis_velocities()[0].unwrap();
                assert!(physical_velocity <= feeds[index] + 1.0e-8);
                let physical_acceleration =
                    sample.profile_sample().acceleration().unwrap() * lengths[index];
                assert!(physical_acceleration.abs() <= 200.0 + 1.0e-7);
            }
        }
    }
    Ok(())
}

/**
 * Report the standard trapezoidal law's explicit inability to honor jerk.
 */
#[test]
fn finite_jerk_constraint_is_rejected() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(100.0)?
                .with_acceleration(200.0)?
                .with_deceleration(200.0)?
                .with_jerk(500.0)?,
        )
        .build()?;
    let sequence = blocks(&axes, &[10.0], &[50.0])?;
    assert!(matches!(
        plan(&sequence, &limits, &ForwardBackwardLookAhead),
        Err(PlanningError::Profile(
            ProfileError::UnsupportedConstraint {
                parameter: "max_jerk"
            }
        ))
    ));
    Ok(())
}
