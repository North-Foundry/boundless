use std::time::Duration;

use boundless_math::Scalar;

use crate::{
    AxisTarget, DistanceMode, ExecutionContext, MotionPlanner, MotionPrimitive, MotionTiming,
    PathMetric, PrimitiveError, PrimitiveResult, TimedMovementPrimitive,
    axes::validate_axis_targets, resolve_axis_targets,
};

/// Plan a named partial target at activation and execute its linear movement.
pub struct LinearMovement {
    targets: Vec<AxisTarget>,
    distance_mode: DistanceMode,
    timing: MotionTiming,
    planner: MotionPlanner,
    execution: Option<TimedMovementPrimitive<'static>>,
}

/// Configure the targets, timing, distance interpretation, and metric for a linear movement.
pub struct LinearMovementBuilder {
    targets: Vec<AxisTarget>,
    distance_mode: DistanceMode,
    timing: Option<MotionTiming>,
    planner: MotionPlanner,
}

impl LinearMovement {
    /**
     * Start building a linear movement with absolute partial targets.
     */
    pub fn builder() -> LinearMovementBuilder {
        LinearMovementBuilder::new()
    }
}

impl LinearMovementBuilder {
    /**
     * Create an empty builder using the Euclidean path metric.
     */
    pub fn new() -> Self {
        Self {
            targets: Vec::new(),
            distance_mode: DistanceMode::Absolute,
            timing: None,
            planner: MotionPlanner::new(),
        }
    }

    /**
     * Append a deferred named axis coordinate or displacement.
     */
    pub fn target(mut self, target: AxisTarget) -> Self {
        self.targets.push(target);
        self
    }

    /**
     * Append a named coordinate or displacement.
     */
    pub fn axis(self, name: impl Into<String>, value: Scalar) -> Self {
        self.target(AxisTarget::new(name, value))
    }

    /**
     * Replace all targets with the supplied deferred named coordinates.
     */
    pub fn targets(mut self, targets: impl IntoIterator<Item = AxisTarget>) -> Self {
        self.targets = targets.into_iter().collect();
        self
    }

    /**
     * Interpret each target as an absolute coordinate or a relative offset.
     */
    pub fn distance_mode(mut self, mode: DistanceMode) -> Self {
        self.distance_mode = mode;
        self
    }

    /**
     * Resolve named values as increments from the position at activation.
     */
    pub fn incremental(self) -> Self {
        self.distance_mode(DistanceMode::Incremental)
    }

    /**
     * Set the requested duration or feed rate.
     */
    pub fn timing(mut self, timing: impl Into<MotionTiming>) -> Self {
        self.timing = Some(timing.into());
        self
    }

    /**
     * Use an application supplied path metric for feed planning and diagnostics.
     */
    pub fn metric(mut self, metric: impl PathMetric + 'static) -> Self {
        self.planner = MotionPlanner::with_metric(metric);
        self
    }

    /**
     * Validate arguments known before activation and create the primitive.
     */
    pub fn build(self) -> Result<LinearMovement, PrimitiveError> {
        validate_axis_targets(&self.targets)?;
        let timing = self.timing.ok_or_else(|| {
            PrimitiveError::new(
                "boundless.motion.primitive.missing_timing",
                "a linear movement requires a duration or feed rate",
            )
        })?;
        if matches!(timing, MotionTiming::Duration(duration) if duration.is_zero()) {
            return Err(PrimitiveError::new(
                "boundless.motion.primitive.zero_duration",
                "a linear movement duration must be positive",
            ));
        }
        Ok(LinearMovement {
            targets: self.targets,
            distance_mode: self.distance_mode,
            timing,
            planner: self.planner,
            execution: None,
        })
    }
}

impl Default for LinearMovementBuilder {
    /**
     * Create a builder with default absolute target semantics and Euclidean metric.
     */
    fn default() -> Self {
        Self::new()
    }
}

impl MotionPrimitive for LinearMovement {
    /**
     * Identify the primitive in execution events.
     */
    fn name(&self) -> &str {
        "linear movement"
    }

    /**
     * Resolve named axes against the current position and plan the movement.
     */
    fn initialize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        let start = context.commanded_position();
        let target = resolve_axis_targets(start, &self.targets, self.distance_mode)?;
        let movement = self
            .planner
            .plan_linear(start.clone(), target, self.timing)?;
        self.execution = Some(TimedMovementPrimitive::new(movement));
        Ok(())
    }

    /**
     * Advance the active linear movement and submit position and analytical diagnostics.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        self.execution
            .as_mut()
            .ok_or_else(|| {
                PrimitiveError::new(
                    "boundless.motion.primitive.not_initialized",
                    "linear movement must be initialized before it can tick",
                )
            })?
            .tick(context, available_time)
    }
}
