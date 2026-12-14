use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{
    AdaptiveWindow, FixedWindow, ForwardBackwardLookAhead, SCurveMotionLaw,
    TrapezoidalProfileGenerator,
};

const CAPACITY: usize = 64;

/**
 * Reserve enough prepared executor storage for the bounded test windows.
 */
fn execution_capacities() -> ExecutionCapacities {
    ExecutionCapacities {
        events: CAPACITY * 2,
        proposals: CAPACITY * 2,
        retirements: CAPACITY * 2,
        transitions: CAPACITY * 2,
        velocity: true,
    }
}

/**
 * Build a one-axis linear machine with the requested derivative limits.
 */
fn axes_and_limits(
    velocity: Scalar,
    acceleration: Scalar,
    deceleration: Scalar,
    jerk: Option<Scalar>,
) -> Result<(AxisSpace, AxisKinematicLimits), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let mut limit = AxisKinematicLimit::default()
        .with_velocity(velocity)?
        .with_acceleration(acceleration)?
        .with_deceleration(deceleration)?;
    if let Some(jerk) = jerk {
        limit = limit.with_jerk(jerk)?;
    }
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis("X", limit)
        .build()?;
    Ok((axes, limits))
}

/**
 * Construct connected affine blocks and optionally add explicit stopping boundaries.
 */
fn line_blocks(
    axes: &AxisSpace,
    points: &[Scalar],
    feeds: &[Scalar],
    stops_after: &[usize],
) -> Result<Vec<MotionBlock>, Box<dyn std::error::Error>> {
    assert_eq!(points.len(), feeds.len() + 1);
    let mut blocks = Vec::with_capacity(feeds.len());
    for (index, (&feed, pair)) in feeds.iter().zip(points.windows(2)).enumerate() {
        let start = axes.position([pair[0]])?;
        let end = axes.position([pair[1]])?;
        let mut block = MotionBlock::new(
            LinearPath::new(start, end)?,
            FeedRate::millimeters_per_second(feed)?,
        );
        if stops_after.contains(&index) {
            block = block.stop_after();
        }
        blocks.push(block);
    }
    Ok(blocks)
}

/**
 * Compare the mutable stream's physical junction speeds with a fresh batch plan.
 */
fn assert_incremental_matches_batch(
    stream: &mut StreamingPlanner<'_>,
    planner: &MotionPlanner,
    limits: &AxisKinematicLimits,
    law: &dyn MotionLaw,
    blocks: &[MotionBlock],
) -> Result<(), Box<dyn std::error::Error>> {
    let expected = planner.plan_sequence(blocks, limits, law, &ForwardBackwardLookAhead)?;
    stream.update()?;
    let actual: Vec<_> = stream.velocities().iter().copied().collect();
    assert_eq!(
        actual.as_slice(),
        expected.boundary_velocities(),
        "incremental boundaries differ for {} blocks",
        blocks.len()
    );
    Ok(())
}

/**
 * Configure bounded execution storage and select prefix certification.
 */
fn streaming_config(certification: bool) -> StreamingConfig {
    StreamingConfig {
        capacity: CAPACITY,
        execution: execution_capacities(),
        certification,
    }
}

/**
 * Create a stream with a caller-owned policy and optional certification.
 */
fn planner_for<'a>(
    axes: &AxisSpace,
    planner: &'a MotionPlanner,
    limits: &'a AxisKinematicLimits,
    law: &'a dyn MotionLaw,
    policy: &'a dyn StreamingPolicy,
    certification: bool,
) -> Result<StreamingPlanner<'a>, Box<dyn std::error::Error>> {
    let executor = MotionExecutor::new(axes.position([0.0])?)?;
    Ok(StreamingPlanner::new(
        executor,
        planner,
        limits,
        law,
        &ForwardBackwardLookAhead,
        policy,
        streaming_config(certification),
    )?)
}

/**
 * Compare every appended prefix with a batch plan and verify terminal-stop relaxation.
 */
#[test]
fn each_append_matches_full_batch_and_can_relax_the_old_terminal_stop()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = axes_and_limits(80.0, 200.0, 200.0, None)?;
    let planner = MotionPlanner::new();
    let law = TrapezoidalProfileGenerator;
    let policy = FixedWindow { blocks: CAPACITY };
    let blocks = line_blocks(
        &axes,
        &[0.0, 100.0, 200.0, 201.0, 301.0, 401.0],
        &[60.0, 60.0, 7.0, 80.0, 35.0],
        &[3],
    )?;
    let mut stream = planner_for(&axes, &planner, &limits, &law, &policy, false)?;
    let mut prefix = Vec::new();

    for block in &blocks {
        stream.push(block.clone())?;
        prefix.push(block.clone());
        assert_incremental_matches_batch(&mut stream, &planner, &limits, &law, &prefix)?;
        let terminal = *stream.velocities().back().unwrap();
        if prefix.len() == 1 {
            assert_eq!(terminal, 0.0);
        } else if prefix.len() == 2 {
            assert!(
                stream.velocities()[1] > 0.0,
                "appending a continuation should relax the former terminal stop"
            );
        }
    }
    Ok(())
}

/**
 * Exercise long-range braking, feed changes, and mandatory stops against batch planning.
 */
#[test]
fn long_range_braking_feed_changes_and_mandatory_stops_match_batch()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = axes_and_limits(120.0, 900.0, 90.0, None)?;
    let planner = MotionPlanner::new();
    let law = TrapezoidalProfileGenerator;
    let policy = FixedWindow { blocks: CAPACITY };
    let mut points = Vec::with_capacity(26);
    let mut position = 0.0;
    points.push(position);
    for index in 0..25 {
        position += if index % 4 == 0 { 0.15 } else { 23.0 };
        points.push(position);
    }
    let feeds = (0..25)
        .map(|index| match index {
            20 => 0.8,
            7..=9 => 35.0,
            _ => 110.0,
        })
        .collect::<Vec<_>>();
    let blocks = line_blocks(&axes, &points, &feeds, &[11, 23])?;
    let mut stream = planner_for(&axes, &planner, &limits, &law, &policy, false)?;
    let mut prefix = Vec::new();

    for block in &blocks {
        stream.push(block.clone())?;
        prefix.push(block.clone());
        assert_incremental_matches_batch(&mut stream, &planner, &limits, &law, &prefix)?;
    }
    assert_eq!(stream.velocities()[12], 0.0);
    assert_eq!(stream.velocities()[24], 0.0);
    Ok(())
}

/**
 * Check adversarial micro-batches containing tiny moves, reversals, and feed cliffs.
 */
#[test]
fn adversarial_extensions_match_after_each_microbatch() -> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = axes_and_limits(100.0, 350.0, 170.0, None)?;
    let planner = MotionPlanner::new();
    let law = TrapezoidalProfileGenerator;
    let policy = AdaptiveWindow {
        target_horizon: Duration::from_secs(2),
        commit_horizon: Duration::from_millis(25),
    };
    let blocks = line_blocks(
        &axes,
        &[
            0.0, 80.0, 81.0, 180.0, 180.25, 260.0, 220.0, 300.0, 301.0, 450.0, 490.0,
        ],
        &[95.0, 12.0, 90.0, 4.0, 70.0, 60.0, 35.0, 100.0, 8.0, 55.0],
        &[4],
    )?;
    let mut stream = planner_for(&axes, &planner, &limits, &law, &policy, false)?;
    let mut prefix = Vec::new();

    for batch in blocks.chunks(3) {
        for block in batch {
            stream.push(block.clone())?;
            prefix.push(block.clone());
        }
        assert_incremental_matches_batch(&mut stream, &planner, &limits, &law, &prefix)?;
    }
    Ok(())
}

/**
 * Compare one-ULP feed changes and widely scaled segments under both standard laws.
 */
#[test]
fn extreme_scale_and_one_ulp_feed_sequences_match_batch_for_both_laws()
-> Result<(), Box<dyn std::error::Error>> {
    for use_s_curve in [false, true] {
        let jerk = use_s_curve.then_some(2.0e7);
        let (axes, limits) = axes_and_limits(2.0e5, 8.0e6, 1.5e6, jerk)?;
        let planner = MotionPlanner::new();
        let trapezoid = TrapezoidalProfileGenerator;
        let s_curve = SCurveMotionLaw;
        let law: &dyn MotionLaw = if use_s_curve { &s_curve } else { &trapezoid };
        let policy = FixedWindow { blocks: CAPACITY };
        let feed: Scalar = 83.0;
        let feeds = [
            feed,
            feed.next_up(),
            feed.next_down(),
            0.75,
            120.0,
            17.0,
            83.0,
        ];
        let points = [
            0.0,
            1.0e-6,
            1.0e-3,
            1.0,
            1.0e3,
            1.0e3 + 0.125,
            1.0e5,
            1.0e5 + 0.01,
        ];
        let blocks = line_blocks(&axes, &points, &feeds, &[4])?;
        let mut stream = planner_for(&axes, &planner, &limits, law, &policy, false)?;
        let mut prefix = Vec::new();

        for block in &blocks {
            stream.push(block.clone())?;
            prefix.push(block.clone());
            assert_incremental_matches_batch(&mut stream, &planner, &limits, law, &prefix)?;
        }
    }
    Ok(())
}

/**
 * Confirm each prefix feed cap lies below the selected law's guaranteed
 * normalized entry floor under the test's favorable axis limits.
 */
fn assert_feed_below_guaranteed_floor(
    blocks: &[MotionBlock],
    limits: &AxisKinematicLimits,
    law: &dyn MotionLaw,
) -> Result<(), Box<dyn std::error::Error>> {
    for (index, block) in blocks.iter().enumerate() {
        let (start, end) = block.geometry().endpoints();
        let length = (end.as_slice()[0] - start.as_slice()[0]).abs();
        let projected = project_linear_constraints(start, end, limits)?;
        let velocity = (block.feed().per_second() / length)
            .min(projected.max_velocity().expect("configured axis velocity"));
        let constraints = ProgressConstraints::new(
            Some(velocity),
            projected.max_acceleration(),
            projected.max_deceleration(),
            projected.max_jerk(),
        )?;
        let floor = law.guaranteed_entry(&constraints)?;
        assert!(
            velocity <= floor,
            "block {index}: feed cap {velocity} exceeds guaranteed floor {floor}"
        );
    }
    Ok(())
}

/**
 * Verify positive certification for both standard laws against six
 * adversarial future extensions, including published duration equivalence.
 */
#[test]
fn certified_prefix_survives_adversarial_extensions_with_batch_durations()
-> Result<(), Box<dyn std::error::Error>> {
    const CERTIFIED_BLOCKS: usize = 4;
    let extension_cases: [(&[Scalar], &[Scalar], &[usize]); 6] = [
        (
            &[100.0, 1_000.0, 4_000.0, 9_000.0],
            &[200.0, 150.0, 100.0],
            &[],
        ),
        (&[100.0, 100.001, 100.002, 110.0], &[0.01, 200.0, 0.02], &[]),
        (&[100.0, 110.0, 110.1, 500.0], &[25.0, 0.01, 200.0], &[0]),
        (&[100.0, 90.0, 90.001, 300.0], &[20.0, 30.0, 30.0], &[]),
        (
            &[100.0, 100.0001, 140.0, 130.0, 1_000.0],
            &[0.1, 30.0, 0.05, 200.0],
            &[],
        ),
        (&[100.0, 101.0, 500.0, 2_000.0], &[0.5, 0.6, 100.0], &[1]),
    ];

    for use_s_curve in [false, true] {
        let jerk = use_s_curve.then_some(1.0e9);
        let (axes, limits) = axes_and_limits(30.0, 1.0e6, 1.0e6, jerk)?;
        let planner = MotionPlanner::new();
        let trapezoid = TrapezoidalProfileGenerator;
        let s_curve = SCurveMotionLaw;
        let law: &dyn MotionLaw = if use_s_curve { &s_curve } else { &trapezoid };
        let policy = FixedWindow { blocks: 0 };
        let prefix = line_blocks(
            &axes,
            &[0.0, 20.0, 40.0, 60.0, 80.0, 100.0],
            &[20.0; 5],
            &[],
        )?;
        assert_feed_below_guaranteed_floor(&prefix, &limits, law)?;

        let mut baseline = planner_for(&axes, &planner, &limits, law, &policy, true)?;
        for block in &prefix {
            baseline.push(block.clone())?;
        }
        let baseline_certified = baseline.update()?;
        assert!(
            baseline_certified >= CERTIFIED_BLOCKS,
            "law {use_s_curve}: expected at least {CERTIFIED_BLOCKS} certified blocks, got {baseline_certified}"
        );
        assert!(baseline.stage()?);
        baseline.publish()?;
        let baseline_durations = (0..CERTIFIED_BLOCKS)
            .map(|index| baseline.movement(index).unwrap().duration())
            .collect::<Vec<_>>();
        let baseline_batch =
            planner.plan_sequence(&prefix, &limits, law, &ForwardBackwardLookAhead)?;
        for (index, &expected_duration) in baseline_durations.iter().enumerate() {
            assert_eq!(
                expected_duration,
                baseline_batch.movements()[index].duration()
            );
        }

        for (points, feeds, stops) in extension_cases {
            let extension = line_blocks(&axes, points, feeds, stops)?;
            let mut extended = prefix.clone();
            extended.extend(extension);
            let batch =
                planner.plan_sequence(&extended, &limits, law, &ForwardBackwardLookAhead)?;
            let mut stream = planner_for(&axes, &planner, &limits, law, &policy, true)?;
            for block in &extended {
                stream.push(block.clone())?;
            }
            let certified = stream.update()?;
            assert!(
                certified >= CERTIFIED_BLOCKS,
                "law {use_s_curve}: extension certified only {certified} blocks"
            );
            let prefix_speeds: Vec<_> = stream
                .velocities()
                .iter()
                .take(CERTIFIED_BLOCKS + 1)
                .copied()
                .collect();
            assert_eq!(
                prefix_speeds.as_slice(),
                &batch.boundary_velocities()[..=CERTIFIED_BLOCKS],
                "certified prefix speeds changed under an admissible extension"
            );
            assert!(stream.stage()?);
            stream.publish()?;
            for (index, &expected_duration) in baseline_durations.iter().enumerate() {
                let published_duration = stream.movement(index).unwrap().duration();
                assert_eq!(published_duration, expected_duration);
                assert_eq!(published_duration, batch.movements()[index].duration());
            }
        }
    }
    Ok(())
}
