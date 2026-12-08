use std::{error::Error, time::Duration};

use thiserror::Error;

use crate::{
    AxisTargetError, CursorError, FaultCode, FaultDetails, FaultSource, MotionError, MotionFault,
    PlanningError, PrimitiveId, ValidationError,
};

/// An active primitive or one of its motion components could not continue.
#[derive(Clone, Debug, Error)]
#[error("{0}")]
pub struct PrimitiveError(#[source] Box<MotionFault>);

impl PrimitiveError {
    /**
     * Report a fault category and readable explanation from a primitive.
     */
    pub fn new(code: impl Into<FaultCode>, message: impl Into<String>) -> Self {
        Self(Box::new(MotionFault::new(
            code,
            "primitive",
            message,
            None,
            Duration::ZERO,
            FaultDetails::default(),
        )))
    }

    /**
     * Identify the motion component that reported the error.
     */
    pub fn with_source(mut self, source: impl Into<FaultSource>) -> Self {
        self.0.source = source.into();
        self
    }

    /**
     * Attach structured details to the eventual motion fault.
     */
    pub fn with_details(mut self, details: FaultDetails) -> Self {
        self.0.details = details;
        self
    }

    /**
     * Preserve an underlying error and its source chain.
     */
    pub fn with_cause(mut self, cause: impl Error + Send + Sync + 'static) -> Self {
        self.0 = Box::new((*self.0).with_cause(cause));
        self
    }

    /**
     * Borrow the structured diagnostic before executor identity and time are attached.
     */
    pub fn diagnostic(&self) -> &MotionFault {
        &self.0
    }

    /**
     * Associate the failure with the active primitive and last committed logical time.
     */
    pub(crate) fn into_fault(
        self,
        primitive_id: PrimitiveId,
        execution_time: Duration,
    ) -> MotionFault {
        let mut fault = *self.0;
        fault.primitive_id = Some(primitive_id);
        fault.execution_time = execution_time;
        fault
    }
}

impl From<MotionError> for PrimitiveError {
    /**
     * Preserve a geometry or interpolation failure from an active primitive.
     */
    fn from(error: MotionError) -> Self {
        let code = match error {
            MotionError::IncompatibleAxisSpace => "boundless.motion.incompatible_axis_space",
            _ => "boundless.motion.interpolation_failed",
        };
        Self::new(code, error.to_string())
            .with_source("interpolator")
            .with_cause(error)
    }
}

impl From<PlanningError> for PrimitiveError {
    /**
     * Preserve the planner's typed error when planning takes place at activation.
     */
    fn from(error: PlanningError) -> Self {
        Self::new("boundless.motion.planning_failed", error.to_string())
            .with_source("planner")
            .with_cause(error)
    }
}

impl From<AxisTargetError> for PrimitiveError {
    /**
     * Preserve a named coordinate resolution failure at activation.
     */
    fn from(error: AxisTargetError) -> Self {
        let code = match error {
            AxisTargetError::UnknownAxis(_) => "boundless.axis.unknown",
            AxisTargetError::DuplicateAxis(_) => "boundless.axis.duplicate_target",
            _ => "boundless.axis.invalid_target",
        };
        Self::new(code, error.to_string()).with_cause(error)
    }
}

impl From<ValidationError> for PrimitiveError {
    /**
     * Carry a validator's diagnostic and original cause through the invocation boundary.
     */
    fn from(error: ValidationError) -> Self {
        Self(Box::new(error.into_fault(None, Duration::ZERO)))
    }
}

impl From<CursorError> for PrimitiveError {
    /**
     * Preserve typed toolkit errors and identify the cursor or trajectory that reported them.
     */
    fn from(error: CursorError) -> Self {
        let (source, code) = match &error {
            CursorError::InvalidVelocity(_) => ("cursor", "boundless.cursor.invalid_velocity"),
            CursorError::UnitMismatch { .. } => ("cursor", "boundless.cursor.incompatible_unit"),
            CursorError::InvalidAdvancement => ("cursor", "boundless.cursor.invalid_distance"),
            CursorError::DisconnectedSegments => {
                ("trajectory", "boundless.trajectory.discontinuous_segment")
            }
            CursorError::EmptyTrajectory
            | CursorError::IncompatibleAxisSpace
            | CursorError::IncompatibleUnits
            | CursorError::ZeroLengthSegment
            | CursorError::CumulativeLengthOverflow
            | CursorError::CumulativeOrderingLost => {
                ("trajectory", "boundless.trajectory.invalid_geometry")
            }
            _ => ("cursor", "boundless.cursor.invalid_path"),
        };
        Self::new(code, error.to_string())
            .with_source(source)
            .with_cause(error)
    }
}
