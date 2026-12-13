use std::{
    error::Error,
    fmt,
    sync::{Arc, OnceLock},
    time::Duration,
};

use crate::{
    AxisTargetError, CursorError, FaultCode, FaultDetails, FaultSource, MotionError, MotionFault,
    PlanningError, PrimitiveId, ValidationError,
};

/// An active primitive or one of its motion components could not continue.
#[derive(Clone, Debug)]
pub struct PrimitiveError {
    fault: OnceLock<Box<MotionFault>>,
    labels: Option<StaticFault>,
}

#[derive(Clone, Debug)]
struct StaticFault {
    cause: Option<Arc<MotionError>>,
    code: &'static str,
    source: &'static str,
    message: &'static str,
}

impl fmt::Display for PrimitiveError {
    /**
     * Materialize a compact error only for explicit rich observation.
     */
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self.diagnostic(), formatter)
    }
}

impl Error for PrimitiveError {
    /**
     * Retain the structured diagnostic in the source chain.
     */
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        Some(self.diagnostic())
    }
}

impl PrimitiveError {
    /**
     * Report a fault category and readable explanation from a primitive.
     */
    pub fn new(code: impl Into<FaultCode>, message: impl Into<String>) -> Self {
        Self::owned(Box::new(MotionFault::new(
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
        self.materialize().source = source.into();
        self
    }

    /**
     * Attach structured details to the eventual motion fault.
     */
    pub fn with_details(mut self, details: FaultDetails) -> Self {
        self.materialize().details = details;
        self
    }

    /**
     * Preserve an underlying error and its source chain.
     */
    pub fn with_cause(self, cause: impl Error + Send + Sync + 'static) -> Self {
        Self::owned(Box::new((*self.take_fault(None)).with_cause(cause)))
    }

    /**
     * Borrow the structured diagnostic before executor identity and time are attached.
     */
    pub fn diagnostic(&self) -> &MotionFault {
        self.fault.get_or_init(|| {
            let labels = self.labels.as_ref().expect("compact fault has labels");
            let mut fault = Box::new(MotionFault::new(
                labels.code,
                labels.source,
                labels.message,
                None,
                Duration::ZERO,
                FaultDetails::default(),
            ));
            if let Some(cause) = &labels.cause {
                fault.attach_sampling_cause(Arc::clone(cause));
            }
            fault
        })
    }

    /**
     * Wrap an existing diagnostic without reboxing validator errors.
     */
    fn owned(fault: Box<MotionFault>) -> Self {
        Self {
            fault: OnceLock::from(fault),
            labels: None,
        }
    }

    /**
     * Obtain writable ownership when attaching application-specific details.
     */
    fn materialize(&mut self) -> &mut MotionFault {
        self.diagnostic();
        self.fault.get_mut().expect("materialized fault")
    }

    /**
     * Represent fixed kernel errors without allocating strings on submission.
     */
    pub(crate) fn prepared(
        code: &'static str,
        source: &'static str,
        message: &'static str,
    ) -> Self {
        Self {
            fault: OnceLock::new(),
            labels: Some(StaticFault {
                cause: None,
                code,
                source,
                message,
            }),
        }
    }

    /**
     * Retain a sampling failure in the slot allocated during preparation.
     */
    pub(crate) fn sampling_failure(
        code: &'static str,
        message: &'static str,
        error: MotionError,
        reserve: &mut Arc<MotionError>,
    ) -> Self {
        let mut failure = Self::prepared(code, "interpolator", message);
        if let Some(slot) = Arc::get_mut(reserve) {
            *slot = error;
            failure.labels.as_mut().expect("prepared labels").cause = Some(Arc::clone(reserve));
        }
        failure
    }

    /**
     * Reserve text storage for the kernel's fixed identifiers and explanations.
     */
    pub(crate) fn reserve_fault() -> Box<MotionFault> {
        Box::new(MotionFault::new(
            String::with_capacity(96),
            String::with_capacity(32),
            String::with_capacity(256),
            None,
            Duration::ZERO,
            FaultDetails::default(),
        ))
    }

    /**
     * Move rich errors directly or populate the one terminal fault slot.
     */
    fn take_fault(mut self, reserve: Option<&mut Option<Box<MotionFault>>>) -> Box<MotionFault> {
        if let Some(fault) = self.fault.take() {
            return fault;
        }
        let labels = self.labels.expect("compact fault has labels");
        let mut fault = reserve
            .and_then(Option::take)
            .unwrap_or_else(Self::reserve_fault);
        fault.code.set_static(labels.code);
        fault.source.set_static(labels.source);
        fault.message.push_str(labels.message);
        if let Some(cause) = labels.cause {
            fault.attach_sampling_cause(cause);
        }
        fault
    }

    /**
     * Associate the failure with the active primitive and last committed logical time.
     */
    pub(crate) fn into_fault(
        self,
        primitive_id: PrimitiveId,
        execution_time: Duration,
        reserve: Option<&mut Option<Box<MotionFault>>>,
    ) -> Box<MotionFault> {
        let mut fault = self.take_fault(reserve);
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
        Self::owned(error.into_boxed_fault())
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
