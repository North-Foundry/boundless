use std::{error::Error, fmt::Display, time::Duration};

use boundless_math::Scalar;

use crate::{AxisConfig, AxisId, AxisLimitBoundary, MotionFault, PrimitiveId};

/// Cloneable error returned when a motion validator rejects an input.
#[derive(Clone, Debug)]
pub struct ValidationError {
    fault: Box<MotionFault>,
}

impl ValidationError {
    /**
     * Wrap a structured fault as a validation error.
     */
    pub fn new(fault: MotionFault) -> Self {
        Self {
            fault: Box::new(fault),
        }
    }

    /**
     * Borrow the complete structured fault without losing its error chain.
     */
    pub fn fault(&self) -> &MotionFault {
        &self.fault
    }

    /**
     * Update a prepared position-limit diagnostic in place.
     *
     * This hidden bridge is used by standard validation templates after they
     * have been moved out of preparation storage.
     */
    #[doc(hidden)]
    pub fn set_prepared_position_value(&mut self, value: Scalar) -> bool {
        self.fault.set_prepared_position_value(value)
    }

    /**
     * Fill a single-use position-limit template using reserved names and optional custom units.
     */
    #[doc(hidden)]
    pub fn set_prepared_position_violation(
        &mut self,
        axis: &AxisConfig,
        violation: (AxisId, AxisLimitBoundary, Scalar, Scalar),
        custom_units: Option<&mut [String; 2]>,
    ) -> bool {
        self.fault
            .set_prepared_position_violation(axis, violation, custom_units)
    }

    /**
     * Convert into an execution fault and attach the caller's context.
     */
    pub fn into_fault(
        self,
        primitive_id: Option<PrimitiveId>,
        execution_time: Duration,
    ) -> MotionFault {
        (*self.fault).with_execution_context(primitive_id, execution_time)
    }

    /**
     * Move the already boxed fault into the executor without another allocation.
     */
    pub(crate) fn into_boxed_fault(self) -> Box<MotionFault> {
        self.fault
    }
}

impl Display for ValidationError {
    /**
     * Format the underlying validation fault.
     */
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        Display::fmt(&self.fault, formatter)
    }
}

impl Error for ValidationError {
    /**
     * Expose the structured fault through standard error chaining.
     */
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        Some(self.fault.as_ref())
    }
}
