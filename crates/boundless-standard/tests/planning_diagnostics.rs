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

/**
 * An external strategy that delegates selection but keeps its internal pass
 * decisions opaque to the optional observer contract.
 */
struct OpaqueForwardBackward;

impl LookAheadStrategy for OpaqueForwardBackward {
    /**
     * Delegate speed selection without publishing internal reductions.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        ForwardBackwardLookAhead.plan(segments, caps, law)
    }
}

/**
 * Verify diagnostics preserve selected speeds while making no invented
 * reduction claims for an external strategy using the default observer.
 */
#[test]
fn external_strategy_reports_selections_without_pass_claims() -> TestResult {
    let axes = AxisSpace::builder().linear("slide").build()?;
    let limit = AxisKinematicLimit::default()
        .with_velocity(40.0)?
        .with_acceleration(2.0)?
        .with_deceleration(3.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit])?;
    let blocks: Vec<_> = (0..3)
        .map(|index| {
            MotionBlock::new(
                LinearPath::new(
                    axes.position([index as Scalar]).unwrap(),
                    axes.position([(index + 1) as Scalar]).unwrap(),
                )
                .unwrap(),
                FeedRate::millimeters_per_second(50.0).unwrap(),
            )
        })
        .collect();
    let (plan, report) = MotionPlanner::new().plan_sequence_with_diagnostics(
        &blocks,
        &limits,
        &TrapezoidalProfileGenerator,
        &OpaqueForwardBackward,
    )?;

    assert_eq!(report.boundaries[1].selected, plan.boundary_velocities()[1]);
    assert!(report.boundaries[1].selected < report.boundaries[1].cap);
    assert!(!report.boundaries[1].law_domain_reduced);
    assert!(!report.boundaries[1].backward_reduced);
    assert!(!report.boundaries[1].forward_reduced);
    Ok(())
}

/**
 * Restrict only the propagation domain while retaining the standard shared
 * trapezoidal generation and reachability implementation.
 */
struct NarrowDomainLaw;

impl MotionProfileGenerator for NarrowDomainLaw {
    /**
     * Use standard rest-to-rest generation for this test law.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        TrapezoidalProfileGenerator.generate(constraints)
    }
}

impl MotionLaw for NarrowDomainLaw {
    /**
     * Restrict propagation to at most 0.25 units of progress per second.
     */
    fn propagation_limit(&self, constraints: &ProgressConstraints) -> Result<Scalar, ProfileError> {
        let maximum = constraints
            .max_velocity()
            .ok_or(ProfileError::InsufficientConstraint {
                parameter: "max_velocity",
            })?;
        Ok(maximum.min(0.25))
    }

    /**
     * Use the standard forward reachability calculation.
     */
    fn reachable_exit(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
    ) -> Result<Scalar, ProfileError> {
        TrapezoidalProfileGenerator.reachable_exit(constraints, entry)
    }

    /**
     * Use the standard reverse reachability calculation.
     */
    fn reachable_entry(
        &self,
        constraints: &ProgressConstraints,
        exit: Scalar,
    ) -> Result<Scalar, ProfileError> {
        TrapezoidalProfileGenerator.reachable_entry(constraints, exit)
    }

    /**
     * Fit the standard profile between the requested normalized speeds.
     */
    fn generate_between(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
        exit: Scalar,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        TrapezoidalProfileGenerator.generate_between(constraints, entry, exit)
    }
}

/**
 * Record a law-domain reduction reported by the standard observing strategy.
 */
#[test]
fn report_marks_shared_law_propagation_domain_reductions() -> TestResult {
    let axes = AxisSpace::builder().linear("slide").build()?;
    let limit = AxisKinematicLimit::default()
        .with_velocity(40.0)?
        .with_acceleration(200.0)?
        .with_deceleration(200.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit])?;
    let blocks: Vec<_> = (0..3)
        .map(|index| {
            MotionBlock::new(
                LinearPath::new(
                    axes.position([index as Scalar]).unwrap(),
                    axes.position([(index + 1) as Scalar]).unwrap(),
                )
                .unwrap(),
                FeedRate::millimeters_per_second(50.0).unwrap(),
            )
        })
        .collect();
    let (_plan, report) = MotionPlanner::new().plan_sequence_with_diagnostics(
        &blocks,
        &limits,
        &NarrowDomainLaw,
        &ForwardBackwardLookAhead,
    )?;

    assert_eq!(report.boundaries[1].selected, 0.25);
    assert_eq!(report.boundaries[1].cap, 40.0);
    assert!(report.boundaries[1].law_domain_reduced);
    Ok(())
}

/**
 * A represented subnormal component has no reliable normalized tangent and
 * must force an explicitly diagnosed stop.
 */
#[test]
fn diagnostics_classify_unrepresentable_subnormal_tangents() -> TestResult {
    let axes = AxisSpace::builder()
        .linear("east")
        .linear("north")
        .build()?;
    let limits = AxisKinematicLimits::new(
        axes.clone(),
        [
            AxisKinematicLimit::default()
                .with_velocity(100.0)?
                .with_acceleration(200.0)?,
            AxisKinematicLimit::default()
                .with_velocity(1.0e-300)?
                .with_acceleration(1.0e-300)?
                .with_deceleration(1.0e-300)?,
        ],
    )?;
    let tiny = Scalar::from_bits(1);
    let blocks = [
        MotionBlock::new(
            LinearPath::new(axes.position([0.0, 0.0])?, axes.position([1.0, tiny])?)?,
            FeedRate::millimeters_per_second(50.0)?,
        ),
        MotionBlock::new(
            LinearPath::new(
                axes.position([1.0, tiny])?,
                axes.position([2.0, 2.0 * tiny])?,
            )?,
            FeedRate::millimeters_per_second(50.0)?,
        ),
    ];
    let (_plan, report) = MotionPlanner::new().plan_sequence_with_diagnostics(
        &blocks,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;

    assert_eq!(
        report.boundaries[1].condition,
        JunctionCondition::UnrepresentableTangent
    );
    assert_eq!(report.boundaries[1].cap, 0.0);
    assert_eq!(report.boundaries[1].selected, 0.0);
    Ok(())
}
