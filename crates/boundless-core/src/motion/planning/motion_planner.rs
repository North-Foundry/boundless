use crate::{
    LinearPath, MotionTiming, PathMetric, Position, TimedMovement, euclidean_linear_length,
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
}

impl Default for MotionPlanner {
    /**
     * Create the planner with Euclidean coordinate-space measurement.
     */
    fn default() -> Self {
        Self::new()
    }
}
