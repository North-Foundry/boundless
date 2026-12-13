use std::{
    collections::BTreeMap,
    error::Error,
    fmt::{Debug, Display, Formatter},
    sync::Arc,
    time::Duration,
};

use crate::{
    AxisConfig, AxisId, AxisLimitBoundary, AxisLimitViolation, AxisLimitsCheckError, AxisUnit,
    PrimitiveId,
};
use boundless_math::Scalar;

/// Extensible diagnostic code identifying a motion fault category.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FaultCode(String);

impl FaultCode {
    /**
     * Create a namespaced fault code, including application-defined values.
     *
     * Applications should use a stable prefix, for example
     * `com.example.motion.limit`.
     */
    pub fn new(code: impl Into<String>) -> Self {
        Self(code.into())
    }

    /**
     * Borrow the stable code string.
     */
    pub fn as_str(&self) -> &str {
        &self.0
    }

    /**
     * Replace the code with a static value using its reserved string storage.
     */
    pub(crate) fn set_static(&mut self, value: &'static str) {
        self.0.clear();
        self.0.push_str(value);
    }
}

impl From<&str> for FaultCode {
    /**
     * Use a string literal as a fault code.
     */
    fn from(code: &str) -> Self {
        Self::new(code)
    }
}

impl From<String> for FaultCode {
    /**
     * Use an owned string as a fault code.
     */
    fn from(code: String) -> Self {
        Self::new(code)
    }
}

impl Display for FaultCode {
    /**
     * Format the code without changing its spelling.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

/// Extensible source label for a motion diagnostic.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FaultSource(String);

impl FaultSource {
    /**
     * Create a source label for core or application-defined diagnostics.
     */
    pub fn new(source: impl Into<String>) -> Self {
        Self(source.into())
    }

    /**
     * Borrow the source label.
     */
    pub fn as_str(&self) -> &str {
        &self.0
    }

    /**
     * Replace the source with a static value using its reserved string storage.
     */
    pub(crate) fn set_static(&mut self, value: &'static str) {
        self.0.clear();
        self.0.push_str(value);
    }
}

impl From<&str> for FaultSource {
    /**
     * Use a string literal as a source label.
     */
    fn from(source: &str) -> Self {
        Self::new(source)
    }
}

impl From<String> for FaultSource {
    /**
     * Use an owned string as a source label.
     */
    fn from(source: String) -> Self {
        Self::new(source)
    }
}

impl Display for FaultSource {
    /**
     * Format the source label without changing its spelling.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

/// Structured application metadata and typed position details for a fault.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FaultDetails {
    metadata: BTreeMap<String, String>,
    position_violation: Option<AxisLimitViolation>,
}

impl FaultDetails {
    /**
     * Create empty diagnostic details.
     */
    pub fn new() -> Self {
        Self::default()
    }

    /**
     * Add or replace one named metadata value.
     */
    pub fn with_metadata(mut self, key: impl Into<String>, value: impl Into<String>) -> Self {
        self.metadata.insert(key.into(), value.into());
        self
    }

    /**
     * Store the typed coordinate violation associated with this fault.
     */
    pub fn with_position_violation(mut self, violation: AxisLimitViolation) -> Self {
        self.position_violation = Some(violation);
        self
    }

    /**
     * Borrow custom metadata in deterministic key order.
     */
    pub fn metadata(&self) -> &BTreeMap<String, String> {
        &self.metadata
    }

    /**
     * Borrow a typed position violation, if this fault has one.
     */
    pub fn position_violation(&self) -> Option<&AxisLimitViolation> {
        self.position_violation.as_ref()
    }
}

/// A cloneable report of a motion or validation fault.
#[derive(Clone)]
pub struct MotionFault {
    /// Stable, extensible diagnostic code.
    pub code: FaultCode,
    /// Component or application that reported the fault.
    pub source: FaultSource,
    /// Human-readable explanation.
    pub message: String,
    /// Primitive active when the fault was detected, when available.
    pub primitive_id: Option<PrimitiveId>,
    /// Virtual execution time associated with the fault.
    pub execution_time: Duration,
    /// Typed and application-defined supplemental details.
    pub details: FaultDetails,
    cause: Option<Arc<dyn Error + Send + Sync + 'static>>,
}

impl MotionFault {
    /**
     * Create a fault without an underlying error cause.
     */
    pub fn new(
        code: impl Into<FaultCode>,
        source: impl Into<FaultSource>,
        message: impl Into<String>,
        primitive_id: Option<PrimitiveId>,
        execution_time: Duration,
        details: FaultDetails,
    ) -> Self {
        Self {
            code: code.into(),
            source: source.into(),
            message: message.into(),
            primitive_id,
            execution_time,
            details,
            cause: None,
        }
    }

    /**
     * Attach a cloneable thread-safe source error while preserving its chain.
     */
    pub fn with_cause<E>(mut self, cause: E) -> Self
    where
        E: Error + Send + Sync + 'static,
    {
        self.cause = Some(Arc::new(cause));
        self
    }

    /**
     * Transfer the prepared interpolation error without allocating a new cause.
     */
    pub(crate) fn attach_sampling_cause(&mut self, cause: Arc<crate::MotionError>) {
        self.cause = Some(cause);
    }

    /**
     * Borrow the underlying source error, if one was attached.
     */
    pub fn cause(&self) -> Option<&(dyn Error + Send + Sync + 'static)> {
        self.cause.as_deref()
    }

    /**
     * Attach execution context while preserving code, details, and error cause.
     */
    pub fn with_execution_context(
        mut self,
        primitive_id: Option<PrimitiveId>,
        execution_time: Duration,
    ) -> Self {
        self.primitive_id = primitive_id;
        self.execution_time = execution_time;
        self
    }

    /**
     * Update prepared position-limit coordinates in the detail and typed cause.
     *
     * This hidden bridge supports standard validators that move a prebuilt
     * diagnostic out of preparation storage on a terminal execution failure.
     */
    pub(crate) fn set_prepared_position_value(&mut self, value: Scalar) -> bool {
        let Some((detail, cause)) = self.prepared_position_parts() else {
            return false;
        };
        detail.value = value;
        cause.value = value;
        true
    }

    /**
     * Fill the preallocated detail and cause from the first rejected bound.
     */
    pub(crate) fn set_prepared_position_violation(
        &mut self,
        axis: &AxisConfig,
        (axis_id, boundary, value, bound): (AxisId, AxisLimitBoundary, Scalar, Scalar),
        custom_units: Option<&mut [String; 2]>,
    ) -> bool {
        let Some((detail, cause)) = self.prepared_position_parts() else {
            return false;
        };
        let name = axis.name();
        if detail.axis_name.capacity() < name.len()
            || cause.axis_name.capacity() < name.len()
            || detail.unit.symbol().is_some()
            || cause.unit.symbol().is_some()
        {
            return false;
        }

        let units = match axis.unit() {
            AxisUnit::Millimeters => [AxisUnit::Millimeters, AxisUnit::Millimeters],
            AxisUnit::Degrees => [AxisUnit::Degrees, AxisUnit::Degrees],
            AxisUnit::Custom(symbol) => {
                let Some(buffers) = custom_units else {
                    return false;
                };
                if buffers
                    .iter()
                    .any(|buffer| buffer.capacity() < symbol.len())
                {
                    return false;
                }
                buffers.each_mut().map(|buffer| {
                    buffer.clear();
                    buffer.push_str(symbol);
                    AxisUnit::Custom(std::mem::take(buffer))
                })
            }
        };
        for (violation, unit) in [detail, cause].into_iter().zip(units) {
            violation.axis_id = axis_id;
            violation.axis_name.clear();
            violation.axis_name.push_str(name);
            violation.boundary = boundary;
            violation.value = value;
            violation.bound = bound;
            violation.unit = unit;
        }
        true
    }

    /**
     * Borrow both writable copies of a uniquely owned prepared position violation.
     */
    fn prepared_position_parts(
        &mut self,
    ) -> Option<(&mut AxisLimitViolation, &mut AxisLimitViolation)> {
        let detail = self.details.position_violation.as_mut()?;
        let cause = Arc::get_mut(self.cause.as_mut()?)?.downcast_mut::<AxisLimitsCheckError>()?;
        match cause {
            AxisLimitsCheckError::Violation(violation) => Some((detail, violation)),
            AxisLimitsCheckError::IncompatibleAxisSpace => None,
        }
    }
}

impl Debug for MotionFault {
    /**
     * Include the diagnostic fields and the chained cause in debug output.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("MotionFault")
            .field("code", &self.code)
            .field("source", &self.source)
            .field("message", &self.message)
            .field("primitive_id", &self.primitive_id)
            .field("execution_time", &self.execution_time)
            .field("details", &self.details)
            .field("cause", &self.cause.as_ref().map(ToString::to_string))
            .finish()
    }
}

impl Display for MotionFault {
    /**
     * Format the code, source, and human-readable fault explanation.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(
            formatter,
            "{} ({}): {}",
            self.code, self.source, self.message
        )
    }
}

impl Error for MotionFault {
    /**
     * Expose the retained source error through standard error chaining.
     */
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        self.cause
            .as_deref()
            .map(|cause| cause as &(dyn Error + 'static))
    }
}
