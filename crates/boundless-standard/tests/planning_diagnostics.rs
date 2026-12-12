use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, ExactStopLookAhead, ForwardBackwardLookAhead,
    TrapezoidalProfileGenerator,
};

type TestResult = Result<(), Box<dyn std::error::Error>>;

/**
 * Check that local restrictions and actual reachability passes remain distinct.
 */
#[test]
fn report_records_both_passes_and_preserves_the_original_plan() -> TestResult {
    let axes = AxisSpace::builder().linear("slide").build()?;
    let limit = AxisKinematicLimit::default()
        .with_velocity(40.0)?
        .with_acceleration(2.0)?
        .with_deceleration(3.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit])?;
    let blocks: Vec<_> = (0..5)
        .map(|i| {
            let start = axes.position([i as Scalar]).unwrap();
            let end = axes.position([(i + 1) as Scalar]).unwrap();
            MotionBlock::new(
                LinearPath::new(start, end).unwrap(),
                FeedRate::millimeters_per_second(50.0).unwrap(),
            )
        })
        .collect();
    let planner = MotionPlanner::new();
    let law = TrapezoidalProfileGenerator;
    let ordinary = planner.plan_sequence(&blocks, &limits, &law, &ForwardBackwardLookAhead)?;
    let (plan, report) = planner.plan_sequence_with_diagnostics(
        &blocks,
        &limits,
        &law,
        &ForwardBackwardLookAhead,
    )?;
    assert_eq!(ordinary.end_times(), plan.end_times());
    assert_eq!(ordinary.boundary_velocities(), plan.boundary_velocities());
    assert_eq!(report.segments.len(), 5);
    assert_eq!(report.segments[0].requested_feed, 50.0);
    assert_eq!(report.segments[0].speed_cap, 40.0);
    assert_eq!(report.boundaries.len(), 6);
    assert!(report.boundaries[1].forward_reduced);
    assert!(report.boundaries[4].backward_reduced);
    for (boundary, &selected) in report.boundaries.iter().zip(plan.boundary_velocities()) {
        assert_eq!(boundary.selected, selected);
        assert!(boundary.selected <= boundary.cap);
    }
    Ok(())
}

/**
 * Geometry may authorize and produce a transition even when a strategy
 * selects rest. A programmed stop is distinct from a tangent mismatch.
 */
#[test]
fn report_distinguishes_stop_causes_from_geometric_blending() -> TestResult {
    let axes = AxisSpace::builder()
        .linear("east")
        .linear("north")
        .build()?;
    let limit = AxisKinematicLimit::default()
        .with_velocity(100.0)?
        .with_acceleration(200.0)?
        .with_deceleration(180.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit; 2])?;
    let mut blocks = Vec::new();
    for pair in [[0., 0.], [10., 0.], [10., 10.], [20., 10.], [20., 20.]].windows(2) {
        let line = LinearPath::new(axes.position(pair[0])?, axes.position(pair[1])?)?;
        let block = MotionBlock::new(line, FeedRate::millimeters_per_second(100.0)?);
        blocks.push(match blocks.len() {
            0 | 1 => block.with_path_control(PathControl::Blend {
                tolerance: PathTolerance::new(0.01)?,
            }),
            2 => block.stop_after(),
            _ => block,
        });
    }
    let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    let (plan, report) = MotionPlanner::new().plan_geometry_with_diagnostics(
        &geometry,
        &limits,
        &TrapezoidalProfileGenerator,
        &ExactStopLookAhead,
    )?;
    assert_eq!(
        plan.source(1),
        Some(SegmentSource::Transition {
            incoming: 0,
            outgoing: 1
        })
    );
    for index in [1, 2] {
        let junction = report.boundaries[index];
        assert_eq!(junction.condition, JunctionCondition::Continuous);
        assert!(junction.cap > 0.0);
        assert_eq!(junction.selected, 0.0);
        assert!(!junction.forward_reduced && !junction.backward_reduced);
    }
    assert_eq!(
        report.boundaries[3].condition,
        JunctionCondition::IncompatibleTangents
    );
    assert_eq!(
        report.boundaries[4].condition,
        JunctionCondition::MandatoryStop
    );
    Ok(())
}
