use boundless_math::Scalar;
use thiserror::Error;

use super::{AxisId, AxisSpace, AxisUnit, Position};

/// Inclusive coordinate bounds for one configured axis.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AxisLimit {
    minimum: Option<Scalar>,
    maximum: Option<Scalar>,
}

impl AxisLimit {
    /**
     * Create inclusive minimum and maximum bounds after validating their order.
     */
    pub fn new(minimum: Option<Scalar>, maximum: Option<Scalar>) -> Result<Self, AxisLimitsError> {
        if minimum.is_some_and(|value| !value.is_finite())
            || maximum.is_some_and(|value| !value.is_finite())
        {
            return Err(AxisLimitsError::NonFiniteBound);
        }
        if let (Some(minimum), Some(maximum)) = (minimum, maximum)
            && minimum > maximum
        {
            return Err(AxisLimitsError::InvertedBounds { minimum, maximum });
        }
        Ok(Self { minimum, maximum })
    }

    /**
     * Return the inclusive lower coordinate bound, if configured.
     */
    pub fn minimum(&self) -> Option<Scalar> {
        self.minimum
    }

    /**
     * Return the inclusive upper coordinate bound, if configured.
     */
    pub fn maximum(&self) -> Option<Scalar> {
        self.maximum
    }
}

/// Typed limits associated with every axis in one immutable axis space.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisLimits {
    axis_space: AxisSpace,
    limits: Vec<AxisLimit>,
}

impl AxisLimits {
    /**
     * Start defining limits by exact configured axis names.
     */
    pub fn builder(axis_space: AxisSpace) -> AxisLimitsBuilder {
        AxisLimitsBuilder::new(axis_space)
    }

    /**
     * Bind one limit entry per axis in declaration order.
     */
    pub fn new(
        axis_space: AxisSpace,
        limits: impl Into<Vec<AxisLimit>>,
    ) -> Result<Self, AxisLimitsError> {
        let limits = limits.into();
        if limits.len() != axis_space.dimension() {
            return Err(AxisLimitsError::DimensionMismatch {
                expected: axis_space.dimension(),
                actual: limits.len(),
            });
        }
        Ok(Self { axis_space, limits })
    }

    /**
     * Create unconstrained entries for every axis in the supplied space.
     */
    pub fn unconstrained(axis_space: AxisSpace) -> Self {
        let limits = vec![AxisLimit::default(); axis_space.dimension()];
        Self { axis_space, limits }
    }

    /**
     * Borrow the axis space to which these ordered limits belong.
     */
    pub fn axis_space(&self) -> &AxisSpace {
        &self.axis_space
    }

    /**
     * Return the limit entry for an axis identifier, if it is in range.
     */
    pub fn get(&self, axis_id: AxisId) -> Option<&AxisLimit> {
        self.limits.get(axis_id.index())
    }

    /**
     * Borrow limit entries in axis declaration order.
     */
    pub fn as_slice(&self) -> &[AxisLimit] {
        &self.limits
    }

    /**
     * Find the first configured bound violated by a position without allocating.
     *
     * The returned tuple contains the axis identifier, crossed boundary,
     * requested coordinate, and configured bound. Callers that need an owned
     * diagnostic can add axis metadata after the shared comparison pass.
     */
    pub fn first_violation(
        &self,
        position: &Position,
    ) -> Result<Option<(AxisId, AxisLimitBoundary, Scalar, Scalar)>, AxisLimitsCheckError> {
        if !self.axis_space.is_compatible(position.axis_space()) {
            return Err(AxisLimitsCheckError::IncompatibleAxisSpace);
        }
        for (index, (&value, limit)) in position.as_slice().iter().zip(&self.limits).enumerate() {
            let axis_id = AxisId::new(index);
            if let Some(minimum) = limit.minimum
                && value < minimum
            {
                return Ok(Some((axis_id, AxisLimitBoundary::Minimum, value, minimum)));
            }
            if let Some(maximum) = limit.maximum
                && value > maximum
            {
                return Ok(Some((axis_id, AxisLimitBoundary::Maximum, value, maximum)));
            }
        }
        Ok(None)
    }

    /**
     * Check a position and construct the first owned typed violation, if any.
     */
    pub fn check_position(&self, position: &Position) -> Result<(), AxisLimitsCheckError> {
        let Some((axis_id, boundary, value, bound)) = self.first_violation(position)? else {
            return Ok(());
        };
        let axis = &self.axis_space.axes()[axis_id.index()];
        Err(AxisLimitsCheckError::Violation(AxisLimitViolation {
            axis_id,
            axis_name: axis.name().to_owned(),
            value,
            bound,
            boundary,
            unit: axis.unit().clone(),
        }))
    }
}

/// Builder for named axis limits with deferred configuration errors.
#[derive(Clone, Debug)]
pub struct AxisLimitsBuilder {
    axis_space: AxisSpace,
    limits: Vec<Option<AxisLimit>>,
    error: Option<AxisLimitsError>,
}

impl AxisLimitsBuilder {
    /**
     * Create an empty named-limit builder for the supplied axis space.
     */
    pub fn new(axis_space: AxisSpace) -> Self {
        let limits = vec![None; axis_space.dimension()];
        Self {
            axis_space,
            limits,
            error: None,
        }
    }

    /**
     * Assign bounds to an exact axis name, retaining the first builder error.
     */
    pub fn axis(mut self, name: impl Into<String>, limit: AxisLimit) -> Self {
        if self.error.is_some() {
            return self;
        }
        let name = name.into();
        match self.axis_space.axis_id(&name) {
            Ok(axis_id) if self.limits[axis_id.index()].is_none() => {
                self.limits[axis_id.index()] = Some(limit);
            }
            Ok(_) => self.error = Some(AxisLimitsError::DuplicateAxisName(name)),
            Err(_) => self.error = Some(AxisLimitsError::UnknownAxis(name)),
        }
        self
    }

    /**
     * Finish configuration, leaving unmentioned axes unconstrained.
     */
    pub fn build(self) -> Result<AxisLimits, AxisLimitsError> {
        if let Some(error) = self.error {
            return Err(error);
        }
        let limits = self
            .limits
            .into_iter()
            .map(|limit| limit.unwrap_or_default())
            .collect();
        Ok(AxisLimits {
            axis_space: self.axis_space,
            limits,
        })
    }
}

/// Which inclusive coordinate boundary a position crossed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AxisLimitBoundary {
    /// The position is below the configured lower coordinate.
    Minimum,
    /// The position is above the configured upper coordinate.
    Maximum,
}

/// A position violation with axis identity and coordinate unit preserved.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisLimitViolation {
    /// Stable axis identifier within the configured space.
    pub axis_id: AxisId,
    /// Configured human-readable axis name.
    pub axis_name: String,
    /// Coordinate that crossed the boundary.
    pub value: Scalar,
    /// Configured minimum or maximum that was crossed.
    pub bound: Scalar,
    /// Boundary crossed by the coordinate.
    pub boundary: AxisLimitBoundary,
    /// Unit declared for the affected axis.
    pub unit: AxisUnit,
}

impl std::fmt::Display for AxisLimitViolation {
    /**
     * Describe the coordinate, bound, and unit involved in a violation.
     */
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let boundary = match self.boundary {
            AxisLimitBoundary::Minimum => "minimum",
            AxisLimitBoundary::Maximum => "maximum",
        };
        write!(
            formatter,
            "axis {} coordinate {} {} {} {}",
            self.axis_name, self.value, boundary, self.bound, self.unit
        )
    }
}

impl std::error::Error for AxisLimitViolation {}

/// Failure when checking a position against typed axis limits.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum AxisLimitsCheckError {
    /// Position and limits use different ordered axis definitions.
    #[error("position belongs to an incompatible axis space")]
    IncompatibleAxisSpace,
    /// A coordinate crossed its inclusive configured bound.
    #[error(transparent)]
    Violation(#[from] AxisLimitViolation),
}

/// Invalid typed axis-limit configuration.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum AxisLimitsError {
    /// Limit entries did not match the axis-space dimension.
    #[error("axis limits contain {actual} entries, expected {expected}")]
    DimensionMismatch { expected: usize, actual: usize },
    /// At least one configured bound was NaN or infinite.
    #[error("axis limits must be finite")]
    NonFiniteBound,
    /// A configured minimum exceeded the configured maximum.
    #[error("minimum {minimum} exceeds maximum {maximum}")]
    InvertedBounds { minimum: Scalar, maximum: Scalar },
    /// A named entry refers to an axis not present in the axis space.
    #[error("axis limits refer to unknown axis: {0}")]
    UnknownAxis(String),
    /// A named axis was assigned limits more than once.
    #[error("axis limits repeat axis: {0}")]
    DuplicateAxisName(String),
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Verify the shared bounds scan reports the first violated boundary by index.
     */
    #[test]
    fn first_violation_returns_typed_values_without_owned_axis_metadata() {
        let axes = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let limits = AxisLimits::builder(axes.clone())
            .axis("X", AxisLimit::new(Some(-1.0), Some(2.0)).unwrap())
            .axis("Y", AxisLimit::new(Some(-3.0), Some(4.0)).unwrap())
            .build()
            .unwrap();
        let position = axes.position([3.0, 5.0]).unwrap();
        assert_eq!(
            limits.first_violation(&position).unwrap(),
            Some((AxisId::new(0), AxisLimitBoundary::Maximum, 3.0, 2.0))
        );
    }
}
