use boundless_math::Scalar;

use crate::{
    AxisKind, AxisKinematicLimits, AxisUnit, FeedRate, Geometry, LinearPath,
    MotionProfileGenerator, MotionTiming, Path, PathLength, PathMetric, Position,
    ProgressConstraints, TimedMovement, euclidean_linear_length,
    motion::kinematics::{
        conservative_quotient, project_curve_endpoints, project_linear_displacements,
    },
    project_linear_constraints,
};

use super::{PlanningError, duration::feed_duration};

/// Resolves programmed geometry into executable timed movements.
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
        let local_displacement = path.local_displacement();
        let length = match &self.metric {
            Some(metric) => metric.affine_length(path)?,
            None => path.euclidean_length()?,
        };
        if length.unit() != &feed.unit().coordinate_unit() {
            return Err(PlanningError::IncompatibleFeedUnit {
                feed: feed.unit(),
                length: length.unit().clone(),
            });
        }
        if length.value() == 0.0
            || local_displacement.is_none() && start.as_slice() == target.as_slice()
        {
            return Err(PlanningError::ZeroLength);
        }

        let projected = if let Some(displacement) = local_displacement {
            if !path.axis_space().is_compatible(limits.axis_space()) {
                return Err(crate::KinematicError::IncompatibleAxisSpace.into());
            }
            project_linear_displacements(displacement, limits)?
        } else {
            project_linear_constraints(start, target, limits)?
        };
        let constraints = feed_constraints(length.value(), feed, projected)?;
        Ok((length, constraints))
    }

    /**
     * Measure and project one affine or certified nonlinear geometric segment.
     */
    pub(super) fn prepare_geometry(
        &self,
        geometry: &Geometry,
        feed: FeedRate,
        limits: &AxisKinematicLimits,
    ) -> Result<(PathLength, ProgressConstraints), PlanningError> {
        if let Some(linear) = geometry.linear() {
            return self.prepare_linear(linear, feed, limits);
        }
        let curve = geometry.curve().ok_or(PlanningError::UnsupportedGeometry)?;
        let length = match &self.metric {
            Some(metric) => metric.curve_length(curve)?,
            None => {
                if curve.axis_space().axes().iter().any(|axis| {
                    axis.kind() != AxisKind::Linear || axis.unit() != &AxisUnit::Millimeters
                }) {
                    return Err(crate::MetricError::UnsupportedAxisSpace.into());
                }
                let length = curve.length();
                if length.unit() != &AxisUnit::Millimeters {
                    return Err(crate::MetricError::UnsupportedAxisSpace.into());
                }
                length
            }
        };
        if !length.value().is_finite() || length.value() <= 0.0 {
            return Err(PlanningError::ZeroLength);
        }
        if length.unit() != &feed.unit().coordinate_unit() {
            return Err(PlanningError::IncompatibleFeedUnit {
                feed: feed.unit(),
                length: length.unit().clone(),
            });
        }

        let (start, target) = geometry.endpoints();
        let projected =
            project_curve_endpoints(curve, limits, start.as_slice(), target.as_slice())?;
        let constraints = feed_constraints(length.value(), feed, projected)?;
        Ok((length, constraints))
    }
}

/**
 * Apply the requested feed as a normalized speed cap alongside projected
 * physical limits, shared by affine and nonlinear geometry.
 */
fn feed_constraints(
    length: boundless_math::Scalar,
    feed: FeedRate,
    projected: ProgressConstraints,
) -> Result<ProgressConstraints, PlanningError> {
    let raw_requested = feed.per_second() / length;
    let Some(requested) = conservative_quotient(feed.per_second(), length) else {
        return Err(PlanningError::InvalidNormalizedConstraint {
            parameter: "velocity",
            value: raw_requested,
        });
    };
    let velocity = projected
        .max_velocity()
        .map_or(requested, |axis| axis.min(requested));
    Ok(ProgressConstraints::new(
        Some(velocity),
        projected.max_acceleration(),
        projected.max_deceleration(),
        projected.max_jerk(),
    )?)
}

impl Default for MotionPlanner {
    /**
     * Create the planner with Euclidean coordinate-space measurement.
     */
    fn default() -> Self {
        Self::new()
    }
}
