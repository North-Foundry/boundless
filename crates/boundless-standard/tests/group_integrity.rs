use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, Dwell, ForwardBackwardLookAhead, PositionLimitValidator,
    TimedMovementPrimitive, TrapezoidalProfileGenerator,
};

type TestResult = Result<(), Box<dyn std::error::Error>>;

struct FailsBetweenEndpoints {
    axes: AxisSpace,
}

impl Path for FailsBetweenEndpoints {
    /**
     * Return the single coordinate space used by the fault fixture.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.axes
    }

    /**
     * Accept exact endpoints and fail interior execution samples.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        if progress == 0.0 {
            output[0] = 0.0;
            Ok(())
        } else if progress == 1.0 {
            output[0] = 1.0;
            Ok(())
        } else {
            Err(MotionError::OutputDimension {
                expected: 1,
                actual: 0,
            })
        }
    }
}

/**
 * Plan a blended right angle whose coordinated execution includes an actual
 * circular curve between two linear movements.
 */
fn curved_plan() -> Result<(AxisSpace, MotionPlan), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
    let positions = [[0.0, 0.0], [100.0, 0.0], [100.0, 100.0]]
        .into_iter()
        .map(|coordinates| axes.position(coordinates))
        .collect::<Result<Vec<_>, _>>()?;
    let blocks = positions
        .windows(2)
        .map(|pair| -> Result<_, Box<dyn std::error::Error>> {
            Ok(MotionBlock::new(
                LinearPath::new(pair[0].clone(), pair[1].clone())?,
                FeedRate::millimeters_per_second(40.0)?,
            )
            .with_path_control(PathControl::Blend {
                tolerance: PathTolerance::new(1.0)?,
            }))
        })
        .collect::<Result<Vec<_>, Box<dyn std::error::Error>>>()?;
    let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    assert!(
        geometry
            .segments()
            .iter()
            .any(|segment| segment.geometry().curve().is_some())
    );
    let limits = AxisKinematicLimits::new(
        axes.clone(),
        [
            AxisKinematicLimit::default()
                .with_velocity(40.0)?
                .with_acceleration(100.0)?
                .with_deceleration(100.0)?,
            AxisKinematicLimit::default()
                .with_velocity(40.0)?
                .with_acceleration(100.0)?
                .with_deceleration(100.0)?,
        ],
    )?;
    let plan = MotionPlanner::new().plan_geometry(
        &geometry,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    Ok((axes, plan))
}

/**
 * Make a borrowed group executor at the plan's exact beginning.
 */
fn curved_executor<'plan>(
    axes: &AxisSpace,
    plan: &'plan MotionPlan,
) -> Result<(MotionExecutor<'plan>, Vec<PrimitiveId>), Box<dyn std::error::Error>> {
    let mut executor = MotionExecutor::new(axes.position([0.0, 0.0])?)?;
    let identifiers = TimedMovementPrimitive::enqueue_plan(&mut executor, plan)?;
    Ok((executor, identifiers))
}

#[path = "group_integrity/faults.rs"]
mod faults;
#[path = "group_integrity/lifecycle.rs"]
mod lifecycle;
#[path = "group_integrity/partitioning.rs"]
mod partitioning;
