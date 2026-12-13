use std::{error::Error, fmt::Display, time::Duration};

use crate::{MotionFault, PrimitiveId};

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
    pub fn set_prepared_position_value(&mut self, value: boundless_math::Scalar) -> bool {
        self.fault.set_prepared_position_value(value)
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
