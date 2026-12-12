use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, ForwardBackwardLookAhead, TrapezoidalProfileGenerator,
};
use std::time::Duration;

type TestResult = Result<(), Box<dyn std::error::Error>>;

/**
 * Reproduce rounded absolute coordinates near four origins. Both sides of
 * each fillet must continue and sampled endpoint derivatives must retain
 * the represented physical velocities.
 */
#[test]
fn rounded_oblique_trim_continues_at_both_arc_junctions() -> TestResult {
    let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
    let limit = AxisKinematicLimit::default()
        .with_velocity(100.0)?
        .with_acceleration(200.0)?
        .with_deceleration(200.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit; 2])?;
    let feed = FeedRate::millimeters_per_minute(6000.0)?;
    for offset in [0.0, 1_000.0, 100_000.0, 1_000_000.0] {
        let points = [[0., 0.], [100., 100.], [101., 100.1]];
        let mut blocks = Vec::new();
        for pair in points.windows(2) {
            let begin = axes.position([pair[0][0] + offset, pair[0][1] + offset])?;
            let end = axes.position([pair[1][0] + offset, pair[1][1] + offset])?;
            blocks.push(
                MotionBlock::new(LinearPath::new(begin, end)?, feed).with_path_control(
                    PathControl::Blend {
                        tolerance: PathTolerance::new(0.01)?,
                    },
                ),
            );
        }
        let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
        let plan = MotionPlanner::new().plan_geometry(
            &geometry,
            &limits,
            &TrapezoidalProfileGenerator,
            &ForwardBackwardLookAhead,
        )?;
        assert!(
            plan.boundary_velocities()[1] > 0.0,
            "origin {offset}: rounded line-to-arc false stop {:?}",
            plan.boundary_velocities()
        );
        assert!(
            plan.boundary_velocities()[2] > 0.0,
            "origin {offset}: rounded arc-to-line false stop {:?}",
            plan.boundary_velocities()
        );
        let CornerDiagnostic::Blended {
            deviation_bound, ..
        } = geometry.diagnostics()[0]
        else {
            panic!()
        };
        assert!(deviation_bound <= 0.01);
        let explicit = MotionPlanner::with_metric(boundless_standard::EuclideanMetric)
            .plan_geometry(
                &geometry,
                &limits,
                &TrapezoidalProfileGenerator,
                &ForwardBackwardLookAhead,
            )?;
        assert_eq!(explicit.boundary_velocities(), plan.boundary_velocities());
        let adapted = MotionBlock::from_path(geometry.segments()[2].geometry(), feed)?;
        assert_eq!(
            adapted.geometry().local_displacement(),
            geometry.segments()[2].geometry().local_displacement()
        );
        for i in 0..2 {
            let sample = plan.movements()[i].sample_at(plan.movements()[i].duration())?;
            let line = geometry.segments()[i].geometry();
            let curve = geometry.segments()[i + 1].geometry();
            for axis in 0..2 {
                let expected_a =
                    sample.commanded_velocity().unwrap().axis_velocities()[axis].unwrap();
                let later = plan.movements()[i + 1]
                    .sample_at(Duration::ZERO)?
                    .commanded_velocity()
                    .unwrap()
                    .axis_velocities()[axis]
                    .unwrap();
                let scale = expected_a.abs().max(later.abs());
                assert!(
                    (expected_a - later).abs() <= 64. * Scalar::EPSILON * scale,
                    "axis {axis} movement {i}: {expected_a} vs {later}"
                );
            }
            assert_eq!(line.endpoints().1, curve.endpoints().0);
        }
    }
    Ok(())
}
