//! Motion capabilities available to instruction implementations.

use std::time::Duration;

use crate::{
    AxisTarget, AxisTargetError, DistanceMode, ExecutionError, FeedRate, FeedUnit, PlanningError,
    Position, PrimitiveError,
};
use thiserror::Error;

/// Capabilities required by the standard G01, G04, G90, and G91 instructions.
///
/// The context is the single authority for programmed position, distance mode,
/// feed rate, and linear submission. Implementations may wrap a real motion
/// queue or a test recorder.
///
/// Applications may implement this trait over their own queue, kinematic
/// transformation, or vendor controller without changing any G-code handler.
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
        crate::resolve_axis_targets(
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
