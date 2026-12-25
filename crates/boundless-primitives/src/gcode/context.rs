use std::time::Duration;

use crate::primitives::{Dwell, LinearPlanning, plan_linear_primitive};
use boundless_sdk::{
    AxisSpace, AxisTarget, AxisTargetError, DistanceMode, ExecutionError, FeedRate, FeedUnit,
    MotionExecutor, MotionExecutorBuilder, MotionPlanner, MotionTiming, MotionValidator,
    PathMetric, PlanningError, Position, PrimitiveError,
};
use thiserror::Error;

/// Capabilities required by the standard G01, G04, G90, and G91 instructions.
///
/// The context is the single authority for programmed position, distance mode,
/// feed rate, and linear submission. Implementations may wrap a real motion
/// queue or a test recorder.
///
/// `ProgrammedMotion` is the Boundless-backed implementation. Applications may
/// implement this trait over their own queue, kinematic transformation, or
/// vendor controller without changing any G-code handler.
pub trait MotionContext {
    /**
     * Borrow the previous programmed or planned endpoint.
     */
    fn programmed_position(&self) -> &Position;

    /**
     * Return the active coordinate interpretation.
     */
    fn distance_mode(&self) -> DistanceMode;

    /**
     * Replace the active coordinate interpretation.
     */
    fn set_distance_mode(&mut self, mode: DistanceMode);

    /**
     * Return the unit used to interpret a G01 `F` value.
     */
    fn feed_unit(&self) -> FeedUnit;

    /**
     * Borrow the currently applicable feed rate.
     */
    fn feed_rate(&self) -> Option<FeedRate>;

    /**
     * Replace or clear the applicable feed rate.
     */
    fn set_feed_rate(&mut self, feed: Option<FeedRate>);

    /**
     * Resolve deferred named targets against the programmed endpoint and distance mode.
     */
    fn resolve_targets(&self, targets: &[AxisTarget]) -> Result<Position, AxisTargetError> {
        boundless_sdk::resolve_axis_targets(
            self.programmed_position(),
            targets,
            self.distance_mode(),
        )
    }

    /**
     * Submit a fully resolved linear target at the supplied feed.
     */
    fn submit_linear(&mut self, target: Position, feed: FeedRate)
    -> Result<(), MotionContextError>;

    /**
     * Submit a timed dwell at the current programmed position.
     *
     * Contexts that cannot schedule dwells return an error.
     */
    fn submit_dwell(&mut self, _duration: Duration) -> Result<(), MotionContextError> {
        Err(MotionContextError::Custom(
            "dwell is not supported by this motion context".into(),
        ))
    }
}

/// Failure reported by a motion-context submission.
#[derive(Debug, Error)]
pub enum MotionContextError {
    /// Existing Boundless planning rejected the movement.
    #[error(transparent)]
    Planning(#[from] PlanningError),
    /// The motion executor rejected queue insertion.
    #[error(transparent)]
    Execution(#[from] ExecutionError),
    /// Primitive construction rejected the request.
    #[error(transparent)]
    Primitive(#[from] PrimitiveError),
    /// An application-defined context rejected the movement.
    #[error("{0}")]
    Custom(String),
}

impl From<String> for MotionContextError {
    /**
     * Convert the input into this context error.
     */
    fn from(message: String) -> Self {
        Self::Custom(message)
    }
}

impl From<&str> for MotionContextError {
    /**
     * Convert the input into this context error.
     */
    fn from(message: &str) -> Self {
        Self::Custom(message.to_owned())
    }
}

/// Boundless-backed programmed motion state with a FIFO timed-movement queue.
pub struct ProgrammedMotion<'execution> {
    planner: MotionPlanner,
    executor: MotionExecutor<'execution>,
    programmed_position: Position,
    distance_mode: DistanceMode,
    feed_rate: Option<FeedRate>,
    feed_unit: FeedUnit,
}

impl ProgrammedMotion<'static> {
    /**
     * Create a context with no initial feed and automatic feed-unit selection.
     */
    pub fn new(initial_position: Position) -> Result<Self, ProgrammedMotionError> {
        Self::builder(initial_position).build()
    }
}

impl<'execution> ProgrammedMotion<'execution> {
    /**
     * Start configuring programmed motion at an initial machine position.
     */
    pub fn builder(initial_position: Position) -> ProgrammedMotionBuilder<'execution> {
        ProgrammedMotionBuilder::new(initial_position)
    }

    /**
     * Borrow the previous programmed or planned endpoint.
     */
    pub fn programmed_position(&self) -> &Position {
        &self.programmed_position
    }

    /**
     * Return the active coordinate interpretation.
     */
    pub fn distance_mode(&self) -> DistanceMode {
        self.distance_mode
    }

    /**
     * Replace the active coordinate interpretation.
     */
    pub fn set_distance_mode(&mut self, mode: DistanceMode) {
        self.distance_mode = mode;
    }

    /**
     * Borrow the applicable feed rate.
     */
    pub fn feed_rate(&self) -> Option<FeedRate> {
        self.feed_rate
    }

    /**
     * Replace or clear the applicable feed rate.
     */
    pub fn set_feed_rate(&mut self, feed: Option<FeedRate>) {
        self.feed_rate = feed;
    }

    /**
     * Return the unit used to interpret a G01 `F` value.
     */
    pub fn feed_unit(&self) -> FeedUnit {
        self.feed_unit
    }

    /**
     * Borrow the underlying executor for lifecycle and tick control.
     */
    pub fn executor(&self) -> &MotionExecutor<'execution> {
        &self.executor
    }

    /**
     * Mutably borrow the executor for start, tick, pause, and reset.
     */
    pub fn executor_mut(&mut self) -> &mut MotionExecutor<'execution> {
        &mut self.executor
    }

    /**
     * Return the number of queued movements, excluding an active primitive.
     */
    pub fn pending_count(&self) -> usize {
        self.executor.snapshot().pending_count()
    }

    /**
     * Rebase programmed coordinates on the executor's last committed position.
     */
    pub fn resync_from_executor(&mut self) {
        self.programmed_position = self.executor.snapshot().commanded_position().clone();
    }
}

impl MotionContext for ProgrammedMotion<'_> {
    /**
     * Delegate programmed-position access.
     */
    fn programmed_position(&self) -> &Position {
        &self.programmed_position
    }

    /**
     * Delegate distance-mode access.
     */
    fn distance_mode(&self) -> DistanceMode {
        self.distance_mode
    }

    /**
     * Delegate distance-mode updates.
     */
    fn set_distance_mode(&mut self, mode: DistanceMode) {
        self.distance_mode = mode;
    }

    /**
     * Delegate feed-unit access.
     */
    fn feed_unit(&self) -> FeedUnit {
        self.feed_unit
    }

    /**
     * Delegate feed-rate access.
     */
    fn feed_rate(&self) -> Option<FeedRate> {
        self.feed_rate
    }

    /**
     * Delegate feed-rate updates.
     */
    fn set_feed_rate(&mut self, feed: Option<FeedRate>) {
        self.feed_rate = feed;
    }

    /**
     * Delegate linear submission to the programming context.
     */
    fn submit_linear(
        &mut self,
        target: Position,
        feed: FeedRate,
    ) -> Result<(), MotionContextError> {
        if target == self.programmed_position {
            return Ok(());
        }
        let primitive = plan_linear_primitive(
            &self.planner,
            self.programmed_position.clone(),
            target.clone(),
            LinearPlanning::Direct(MotionTiming::FeedRate(feed)),
        )?;
        self.executor.enqueue(primitive)?;
        self.programmed_position = target;
        Ok(())
    }

    /**
     * Enqueue a timed dwell without changing the programmed endpoint or feed.
     */
    fn submit_dwell(&mut self, duration: Duration) -> Result<(), MotionContextError> {
        self.executor.enqueue(Dwell::new(duration)?)?;
        Ok(())
    }
}

/// Builder for [`ProgrammedMotion`].
pub struct ProgrammedMotionBuilder<'execution> {
    initial_position: Position,
    planner: MotionPlanner,
    executor: MotionExecutorBuilder<'execution>,
    feed_rate: Option<FeedRate>,
    feed_unit: Option<FeedUnit>,
    distance_mode: DistanceMode,
}

impl<'execution> ProgrammedMotionBuilder<'execution> {
    /**
     * Create a builder with absolute programming and no initial feed.
     */
    fn new(initial_position: Position) -> Self {
        Self {
            initial_position,
            planner: MotionPlanner::new(),
            executor: MotionExecutor::builder(),
            feed_rate: None,
            feed_unit: None,
            distance_mode: DistanceMode::Absolute,
        }
    }

    /**
     * Supply an explicitly configured initial feed rate.
     */
    pub fn feed_rate(mut self, feed: FeedRate) -> Self {
        self.feed_rate = Some(feed);
        self
    }

    /**
     * Override the unit used to interpret G01 `F` values.
     */
    pub fn feed_unit(mut self, unit: FeedUnit) -> Self {
        self.feed_unit = Some(unit);
        self
    }

    /**
     * Configure the initial distance mode, absolute by default.
     */
    pub fn distance_mode(mut self, mode: DistanceMode) -> Self {
        self.distance_mode = mode;
        self
    }

    /**
     * Measure linear path length with an application-supplied metric.
     */
    pub fn metric(mut self, metric: impl PathMetric + 'static) -> Self {
        self.planner = MotionPlanner::with_metric(metric);
        self
    }

    /**
     * Append an ordered motion validator to the executor.
     */
    pub fn validator(mut self, validator: impl MotionValidator + 'execution) -> Self {
        self.executor = self.executor.validator(validator);
        self
    }

    /**
     * Build the programmed-motion context and idle executor.
     */
    pub fn build(self) -> Result<ProgrammedMotion<'execution>, ProgrammedMotionError> {
        let feed_unit = self
            .feed_unit
            .or_else(|| self.feed_rate.map(FeedRate::unit))
            .unwrap_or_else(|| default_feed_unit(self.initial_position.axis_space()));
        if let Some(feed) = self.feed_rate
            && feed.unit() != feed_unit
        {
            return Err(ProgrammedMotionError::FeedUnitMismatch {
                expected: feed_unit,
                actual: feed.unit(),
            });
        }
        let executor = self
            .executor
            .initial_position(self.initial_position.clone())
            .build()?;
        Ok(ProgrammedMotion {
            planner: self.planner,
            executor,
            programmed_position: self.initial_position,
            distance_mode: self.distance_mode,
            feed_rate: self.feed_rate,
            feed_unit,
        })
    }
}

/**
 * Choose a default feed unit from the machine axes.
 */
fn default_feed_unit(axis_space: &AxisSpace) -> FeedUnit {
    if axis_space
        .axes()
        .iter()
        .any(|axis| matches!(axis.unit(), boundless_sdk::AxisUnit::Millimeters))
    {
        FeedUnit::MillimetersPerMinute
    } else {
        FeedUnit::DegreesPerMinute
    }
}

/// Invalid programmed-motion configuration.
#[derive(Debug, Error)]
pub enum ProgrammedMotionError {
    /// The executable initial position was rejected.
    #[error(transparent)]
    Execution(#[from] ExecutionError),
    /// The initial feed uses a different unit from the configured F interpretation.
    #[error("initial feed unit {actual} does not match configured F unit {expected}")]
    FeedUnitMismatch {
        /// Configured G01 feed unit.
        expected: FeedUnit,
        /// Initial feed unit.
        actual: FeedUnit,
    },
}
