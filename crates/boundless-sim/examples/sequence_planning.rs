use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_sim::{Simulation, Trace};
use boundless_standard::{
    ExactStopLookAhead, ForwardBackwardLookAhead, TrapezoidalProfileGenerator,
};

/**
 * Compare sequence strategies and simulate representative feed-programmed paths.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    compare_three_block_strategies()?;
    simulate_short_blocks_with_braking()?;
    simulate_synchronized_multidimensional_motion()?;
    simulate_sharp_corner()?;
    Ok(())
}

/**
 * Compare the exact-stop and forward/backward strategies on three 100 mm blocks.
 */
fn compare_three_block_strategies() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let limits = limits_for(&axes, &[("X", 100.0, 200.0, 200.0)])?;
    let blocks = linear_blocks(&axes, &[[100.0], [200.0], [300.0]], &[100.0, 50.0, 80.0])?;
    let planner = MotionPlanner::new();
    let law = TrapezoidalProfileGenerator;

    let exact_stop = planner.plan_sequence(&blocks, &limits, &law, &ExactStopLookAhead)?;
    let forward_backward =
        planner.plan_sequence(&blocks, &limits, &law, &ForwardBackwardLookAhead)?;

    assert_eq!(exact_stop.boundary_velocities(), &[0.0, 0.0, 0.0, 0.0]);
    assert_close(
        forward_backward.boundary_velocities(),
        &[0.0, 50.0, 50.0, 0.0],
    );
    assert_duration_close(exact_stop.duration(), 5.4);
    assert_duration_close(forward_backward.duration(), 4.790625);

    println!("three 100 mm blocks (100, 50, 80 mm/s):");
    simulate_plan("exact stop", &axes, vec![0.0], exact_stop)?;
    simulate_plan("forward/backward", &axes, vec![0.0], forward_backward)?;
    Ok(())
}

/**
 * Exercise braking across short blocks where the programmed feeds are not reachable.
 */
fn simulate_short_blocks_with_braking() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let limits = limits_for(&axes, &[("X", 100.0, 200.0, 200.0)])?;
    let blocks = linear_blocks(
        &axes,
        &[[100.0], [105.0], [110.0], [115.0], [120.0]],
        &[100.0, 100.0, 100.0, 100.0, 100.0],
    )?;
    let plan = MotionPlanner::new().plan_sequence(
        &blocks,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;

    let internal_speeds = &plan.boundary_velocities()[1..5];
    assert!(internal_speeds.iter().all(|&speed| speed > 0.0));
    assert!(internal_speeds.windows(2).all(|pair| pair[0] > pair[1]));
    println!("short blocks with braking:");
    simulate_plan("forward/backward", &axes, vec![0.0], plan)?;
    Ok(())
}

/**
 * Show synchronized motion on two axes sharing one normalized profile.
 */
fn simulate_synchronized_multidimensional_motion() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
    let limits = limits_for(
        &axes,
        &[("X", 100.0, 200.0, 200.0), ("Y", 50.0, 100.0, 100.0)],
    )?;
    let blocks = linear_blocks(&axes, &[[100.0, 50.0], [200.0, 100.0]], &[100.0, 100.0])?;
    let plan = MotionPlanner::new().plan_sequence(
        &blocks,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;

    assert!(
        plan.sample_at(plan.duration() / 2)?
            .commanded_velocity()
            .is_some()
    );
    println!("synchronized X/Y motion:");
    let trace = simulate_plan("forward/backward", &axes, vec![0.0, 0.0], plan)?;
    for sample in trace.samples() {
        assert!((sample.coordinates()[1] - sample.coordinates()[0] / 2.0).abs() <= 1e-10);
    }
    Ok(())
}

/**
 * Demonstrate the mandatory stop where consecutive paths form a sharp corner.
 */
fn simulate_sharp_corner() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
    let limits = limits_for(
        &axes,
        &[("X", 100.0, 200.0, 200.0), ("Y", 100.0, 200.0, 200.0)],
    )?;
    let blocks = linear_blocks(&axes, &[[100.0, 0.0], [100.0, 100.0]], &[100.0, 100.0])?;
    let plan = MotionPlanner::new().plan_sequence(
        &blocks,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;

    assert_eq!(plan.boundary_velocities(), &[0.0, 0.0, 0.0]);
    println!("sharp 90-degree corner:");
    simulate_plan("forward/backward", &axes, vec![0.0, 0.0], plan)?;
    Ok(())
}

/**
 * Build axis limits from tuples of axis name, speed, acceleration, and deceleration.
 */
fn limits_for(
    axes: &AxisSpace,
    limits: &[(&str, Scalar, Scalar, Scalar)],
) -> Result<AxisKinematicLimits, Box<dyn std::error::Error>> {
    let mut builder = AxisKinematicLimits::builder(axes.clone());
    for &(axis, velocity, acceleration, deceleration) in limits {
        builder = builder.axis(
            axis,
            AxisKinematicLimit::default()
                .with_velocity(velocity)?
                .with_acceleration(acceleration)?
                .with_deceleration(deceleration)?,
        );
    }
    Ok(builder.build()?)
}

/**
 * Construct connected feed blocks from ordered absolute endpoint coordinates.
 */
fn linear_blocks(
    axes: &AxisSpace,
    targets: &[impl AsRef<[Scalar]>],
    feeds: &[Scalar],
) -> Result<Vec<MotionBlock>, Box<dyn std::error::Error>> {
    assert_eq!(targets.len(), feeds.len());
    let mut start = axes.position(vec![0.0; axes.dimension()])?;
    let mut blocks = Vec::with_capacity(targets.len());
    for (target, &feed) in targets.iter().zip(feeds) {
        let target = axes.position(target.as_ref().to_vec())?;
        blocks.push(MotionBlock::new(
            LinearPath::new(start, target.clone())?,
            FeedRate::millimeters_per_second(feed)?,
        ));
        start = target;
    }
    Ok(blocks)
}

/**
 * Sample derivatives before consuming a plan, then simulate and verify all boundaries.
 */
fn simulate_plan(
    label: &str,
    axes: &AxisSpace,
    initial_position: Vec<Scalar>,
    plan: MotionPlan,
) -> Result<Trace, Box<dyn std::error::Error>> {
    println!(
        "  {label}: boundaries {:?} mm/s, duration {:?}",
        plan.boundary_velocities(),
        plan.duration()
    );
    for (index, movement) in plan.movements().iter().enumerate() {
        let sample = movement.profile_sample_at(movement.duration() / 2)?;
        println!(
            "    block {index} midpoint: progress {:.4}, velocity {:?}, acceleration {:?}, jerk {:?}",
            sample.progress(),
            sample.velocity(),
            sample.acceleration(),
            sample.jerk()
        );
    }

    let expected_end_times = plan.end_times().to_vec();
    let expected_endpoints: Vec<Vec<Scalar>> = plan
        .movements()
        .iter()
        .map(|movement| movement.target().as_slice().to_vec())
        .collect();
    let expected_duration = plan.duration();
    let mut simulation = Simulation::builder()
        .axis_space(axes.clone())
        .initial_position(initial_position)
        .cycle_time(Duration::from_millis(5))
        .build()?;
    for movement in plan.into_movements() {
        simulation.append(movement)?;
    }
    let trace = simulation.run()?;
    verify_trace(
        &trace,
        &expected_end_times,
        &expected_endpoints,
        expected_duration,
    )?;
    println!(
        "    verified {} boundaries and final coordinates {:?}",
        expected_end_times.len(),
        trace
            .samples()
            .last()
            .expect("simulation includes a final sample")
            .coordinates()
    );
    Ok(trace)
}

/**
 * Check every planned endpoint timestamp and coordinate in the in-memory trace.
 */
fn verify_trace(
    trace: &Trace,
    end_times: &[Duration],
    endpoints: &[Vec<Scalar>],
    duration: Duration,
) -> Result<(), Box<dyn std::error::Error>> {
    assert_eq!(end_times.len(), endpoints.len());
    for (movement_index, (&end_time, endpoint)) in end_times.iter().zip(endpoints).enumerate() {
        let time_ns = u64::try_from(end_time.as_nanos())?;
        let sample = trace
            .samples()
            .iter()
            .find(|sample| sample.time_ns() == time_ns)
            .ok_or("planned movement boundary is missing from trace")?;
        assert_eq!(sample.movement_index(), Some(movement_index));
        assert_eq!(sample.coordinates(), endpoint);
        assert!(sample.commanded_velocity().is_none());
    }
    let final_sample = trace.samples().last().ok_or("trace has no samples")?;
    assert_eq!(final_sample.time_ns(), u64::try_from(duration.as_nanos())?);
    assert_eq!(
        final_sample.coordinates(),
        endpoints.last().ok_or("empty plan")?
    );
    Ok(())
}

/**
 * Compare an executable duration with a continuous-time reference in seconds.
 */
fn assert_duration_close(actual: Duration, expected_seconds: Scalar) {
    let actual_seconds = actual.as_secs_f64();
    assert!((actual_seconds - expected_seconds).abs() <= 2e-9);
}

/**
 * Compare planned boundary speeds using a small absolute tolerance.
 */
fn assert_close(actual: &[Scalar], expected: &[Scalar]) {
    assert_eq!(actual.len(), expected.len());
    for (&actual, &expected) in actual.iter().zip(expected) {
        assert!((actual - expected).abs() <= 1e-10);
    }
}
