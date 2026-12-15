use boundless_sdk::{
    AxisKinematicLimits, FeedRate, MotionPlanner, MotionProfileGenerator, MotionTiming,
    PlanningError, Position,
};

use super::TimedMovementPrimitive;

/// How one linear movement should be planned before execution.
pub(crate) enum LinearPlanning<'a> {
    /// Plan from an explicit duration or feed rate without extra constraints.
    Direct(MotionTiming),
    /// Plan a feed-programmed movement constrained by per-axis kinematic limits.
    Constrained {
        /// Feed rate interpreted with the configured path metric.
        feed: FeedRate,
        /// Per-axis velocity, acceleration, and deceleration limits.
        limits: &'a AxisKinematicLimits,
        /// Profile generator used to construct the temporal profile.
        generator: &'a dyn MotionProfileGenerator,
    },
}

/**
 * Plan one linear movement and wrap the resulting movement in an owned primitive.
 */
pub(crate) fn plan_linear_primitive(
    planner: &MotionPlanner,
    start: Position,
    target: Position,
    planning: LinearPlanning<'_>,
) -> Result<TimedMovementPrimitive<'static>, PlanningError> {
    let movement = match planning {
        LinearPlanning::Direct(timing) => planner.plan_linear(start, target, timing)?,
        LinearPlanning::Constrained {
            feed,
            limits,
            generator,
        } => planner.plan_linear_constrained(start, target, feed, limits, generator)?,
    };
    Ok(TimedMovementPrimitive::new(movement))
}
