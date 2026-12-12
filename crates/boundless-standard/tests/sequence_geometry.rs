use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{ForwardBackwardLookAhead, TrapezoidalProfileGenerator};

/**
 * The application measures tool travel in millimeters along its first slide.
 * Other coordinates, including rotary axes, follow that slide.
 */
struct SlideTravel;

impl PathMetric for SlideTravel {
    /**
     * Use the slide displacement alone for physical feed programming.
     */
    fn linear_length(
        &self,
        start: &Position,
        target: &Position,
    ) -> Result<PathLength, MetricError> {
        PathLength::new(
            (target.as_slice()[0] - start.as_slice()[0]).abs(),
            AxisUnit::Millimeters,
        )
    }
}

/**
 * Construct a feed block between two absolute positions.
 */
fn block(start: &Position, target: &Position) -> MotionBlock {
    MotionBlock::new(
        LinearPath::new(start.clone(), target.clone()).unwrap(),
        FeedRate::millimeters_per_second(100.0).unwrap(),
    )
}

/**
 * Check independent limiting axes analytically and verify the whole signed
 * velocity vector at a joint between unequal lengths in a mixed space.
 */
#[test]
fn shared_progress_respects_each_moving_axis() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("slide")
        .linear("cross")
        .rotary("table")
        .linear("idle")
        .build()?;
    let limits = AxisKinematicLimits::new(
        axes.clone(),
        [
            AxisKinematicLimit::default().with_velocity(20.0)?,
            AxisKinematicLimit::default().with_acceleration(25.0)?,
            AxisKinematicLimit::default().with_deceleration(50.0)?,
            AxisKinematicLimit::default().with_jerk(0.01)?,
        ],
    )?;
    let start = axes.position([0.0, 0.0, 0.0, 7.0])?;
    let joint = axes.position([100.0, -50.0, 200.0, 7.0])?;
    let end = axes.position([150.0, -75.0, 300.0, 7.0])?;
    let blocks = [
        block(&start, &joint).require_axis_law("idle", "other")?,
        block(&joint, &end).require_axis_law("table", "trapezoidal")?,
    ];
    let law = &TrapezoidalProfileGenerator;
    let strategy = &ForwardBackwardLookAhead;
    assert!(matches!(
        MotionPlanner::new().plan_sequence(&blocks, &limits, law, strategy),
        Err(PlanningError::Metric(MetricError::UnsupportedAxisSpace))
    ));
    let planner = MotionPlanner::with_metric(SlideTravel);
    let plan = planner.plan_sequence(&blocks, &limits, law, strategy)?;
    assert_eq!(plan.boundary_velocities(), &[0.0, 20.0, 0.0]);
    // Travel at 20 with ramps of 20/50 and 20/25 seconds.
    assert!((plan.duration().as_secs_f64() - 8.1).abs() <= 2.1e-9);
    for movement in plan.movements() {
        for n in 0..=100 {
            let sample = movement.sample_at(movement.duration() * n / 100)?;
            let q = sample.position().as_slice();
            assert_eq!(q[1], -q[0] / 2.0);
            assert_eq!(q[2], q[0] * 2.0);
            assert_eq!(q[3], 7.0);
            let velocity = sample.commanded_velocity().unwrap().axis_velocities();
            let slide = velocity[0].unwrap();
            assert!((0.0..=20.0 + 1e-12).contains(&slide));
            assert_eq!(
                velocity,
                &[
                    Some(slide),
                    Some(-slide / 2.0),
                    Some(2.0 * slide),
                    Some(0.0)
                ]
            );
            if let Some(acceleration) = sample.profile_sample().acceleration() {
                let physical = acceleration * movement.path_length().unwrap().value();
                assert!((-25.0 - 1e-12..=50.0 + 1e-12).contains(&physical));
            }
        }
    }
    for (movement, time) in [
        (&plan.movements()[0], plan.end_times()[0]),
        (&plan.movements()[1], Duration::ZERO),
    ] {
        assert_eq!(
            movement
                .commanded_velocity_at(time)?
                .unwrap()
                .axis_velocities(),
            &[Some(20.0), Some(-10.0), Some(40.0), Some(0.0)]
        );
    }
    let incompatible = block(&start, &joint).require_axis_law("table", "external")?;
    assert!(matches!(
        planner.plan_sequence(&[incompatible], &limits, law, strategy),
        Err(PlanningError::IncompatibleLaw { axis: 2, .. })
    ));
    Ok(())
}

/**
 * Reject invalid geometry before generation and stop at every exact corner.
 */
#[test]
fn corners_reversals_and_invalid_geometry() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("a").linear("b").build()?;
    let limits = AxisKinematicLimits::new(
        axes.clone(),
        [AxisKinematicLimit::default()
            .with_acceleration(50.0)?
            .with_deceleration(50.0)?; 2],
    )?;
    let a = axes.position([0.0, 0.0])?;
    let b = axes.position([10.0, 0.0])?;
    let c = axes.position([10.0, 10.0])?;
    let plan = |blocks: &[MotionBlock]| {
        MotionPlanner::new().plan_sequence(
            blocks,
            &limits,
            &TrapezoidalProfileGenerator,
            &ForwardBackwardLookAhead,
        )
    };
    assert_eq!(
        plan(&[block(&a, &b), block(&b, &c), block(&c, &b)])?.boundary_velocities(),
        &[0.0; 4]
    );
    assert!(matches!(
        plan(&[block(&a, &b), block(&c, &b)]),
        Err(PlanningError::Disconnected { index: 1 })
    ));
    assert!(matches!(
        plan(&[block(&a, &a)]),
        Err(PlanningError::ZeroLength)
    ));
    let reversed = AxisSpace::builder().linear("b").linear("a").build()?;
    assert!(matches!(
        plan(&[
            block(&a, &b),
            block(
                &reversed.position([10.0, 0.0])?,
                &reversed.position([20.0, 0.0])?
            )
        ]),
        Err(PlanningError::Geometry(MotionError::IncompatibleAxisSpace))
    ));
    Ok(())
}

/**
 * Do not overflow a finite feed or round a joint above its limiting axis.
 */
#[test]
fn physical_speed_caps_survive_round_trips() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("slide")
        .linear("cross")
        .build()?;
    let limit = AxisKinematicLimit::default()
        .with_acceleration(10.0)?
        .with_deceleration(10.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit; 2])?;
    let start = axes.position([0.0, 0.0])?;
    let request = MotionBlock::new(
        LinearPath::new(start.clone(), axes.position([3.0, 0.0])?)?,
        FeedRate::millimeters_per_second(Scalar::MAX)?,
    );
    let planner = MotionPlanner::new();
    planner.plan_sequence(
        &[request],
        &limits,
        &TrapezoidalProfileGenerator,
        &boundless_standard::ExactStopLookAhead,
    )?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit.with_velocity(0.33)?, limit])?;
    let joint = axes.position([3.0, 4.0])?;
    let plan = planner.plan_sequence(
        &[
            block(&start, &joint),
            block(&joint, &axes.position([6.0, 8.0])?),
        ],
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    let sample = plan.sample_at(plan.end_times()[0])?;
    let speed = sample.commanded_velocity().unwrap().axis_velocities()[0].unwrap();
    assert!(speed <= 0.33 && speed > 0.32999999999999);
    Ok(())
}
