use crate::{
    AxisKinematicLimits, FeedRate, LinearPath, MotionProfileGenerator, MotionTiming, PathLength,
    PathMetric, Position, ProgressConstraints, TimedMovement, euclidean_linear_length,
    project_linear_constraints,
};

use super::{PlanningError, duration::feed_duration};

/// Resolves linear motion programming into an executable timed movement.
pub struct MotionPlanner {
    metric: Option<Box<dyn PathMetric>>,
}

impl MotionPlanner {
    /**
     * Use the default Euclidean metric for linear and rotary spaces.
     */
    pub fn new() -> Self {
        Self { metric: None }
    }

    /**
     * Construct a planner with an application-supplied metric.
     */
    pub fn with_metric(metric: impl PathMetric + 'static) -> Self {
        Self {
            metric: Some(Box::new(metric)),
        }
    }

    /**
     * Resolve the requested time or feed and retain any available path length.
     * With an explicit duration, a metric failure leaves path length unavailable.
     */
    pub fn plan_linear(
        &self,
        start: Position,
        target: Position,
        timing: impl Into<MotionTiming>,
    ) -> Result<TimedMovement, PlanningError> {
        let path = LinearPath::new(start, target)?;
        let (start, target) = path.endpoints();
        let timing = timing.into();
        let length = match &self.metric {
            Some(metric) => metric.linear_length(start, target),
            None => euclidean_linear_length(start, target),
        };
        let (duration, length) = match timing {
            MotionTiming::Duration(duration) => (duration, length.ok()),
            MotionTiming::FeedRate(feed) => {
                let length = length?;
                if length.unit() != &feed.unit().coordinate_unit() {
                    return Err(PlanningError::IncompatibleFeedUnit {
                        feed: feed.unit(),
                        length: length.unit().clone(),
                    });
                }
                if length.value() == 0.0 || start.as_slice() == target.as_slice() {
                    return Err(PlanningError::ZeroLength);
                }
                let duration = feed_duration(length.value(), feed)?;
                (duration, Some(length))
            }
        };
        Ok(TimedMovement::from_plan(path, duration, timing, length)?)
    }

    /**
     * Resolve a feed-programmed affine movement against per-axis kinematic
     * limits and a caller-supplied profile generator. The requested feed and
     * every projected axis limit act as upper bounds.
     */
    pub fn plan_linear_constrained(
        &self,
        start: Position,
        target: Position,
        feed: FeedRate,
        limits: &AxisKinematicLimits,
        generator: &dyn MotionProfileGenerator,
    ) -> Result<TimedMovement, PlanningError> {
        let path = LinearPath::new(start, target)?;
        let (length, constraints) = self.prepare_linear(&path, feed, limits)?;
        let profile = generator.generate(&constraints)?;
        Ok(TimedMovement::from_plan_with_profile(
            path,
            profile,
            MotionTiming::FeedRate(feed),
            Some(length),
        )?)
    }

    /**
     * Measure and project each feed-programmed segment once, independently
     * of how its boundary conditions will be selected.
     */
    pub(super) fn prepare_linear(
        &self,
        path: &LinearPath,
        feed: FeedRate,
        limits: &AxisKinematicLimits,
    ) -> Result<(PathLength, ProgressConstraints), PlanningError> {
        let (start, target) = path.endpoints();
        let length = match &self.metric {
            Some(metric) => metric.linear_length(start, target)?,
            None => euclidean_linear_length(start, target)?,
        };
        if length.unit() != &feed.unit().coordinate_unit() {
            return Err(PlanningError::IncompatibleFeedUnit {
                feed: feed.unit(),
                length: length.unit().clone(),
            });
        }
        if length.value() == 0.0 || start.as_slice() == target.as_slice() {
            return Err(PlanningError::ZeroLength);
        }

        let projected = project_linear_constraints(start, target, limits)?;
        let requested = feed.per_second() / length.value();
        if !requested.is_finite() || requested <= 0.0 {
            return Err(PlanningError::InvalidNormalizedConstraint {
                parameter: "velocity",
                value: requested,
            });
        }
        let velocity = projected
            .max_velocity()
            .map_or(requested, |axis| axis.min(requested));
        let constraints = ProgressConstraints::new(
            Some(velocity),
            projected.max_acceleration(),
            projected.max_deceleration(),
            projected.max_jerk(),
        )?;
        Ok((length, constraints))
    }
}

impl Default for MotionPlanner {
    /**
     * Create the planner with Euclidean coordinate-space measurement.
     */
    fn default() -> Self {
        Self::new()
    }
}
