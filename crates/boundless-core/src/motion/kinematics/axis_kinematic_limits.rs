use super::{AxisKinematicLimit, KinematicError};
use crate::{AxisId, AxisSpace};

/// Per-axis kinematic limits associated with one immutable axis space.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisKinematicLimits {
    axis_space: AxisSpace,
    limits: Vec<AxisKinematicLimit>,
}

impl AxisKinematicLimits {
    /**
     * Bind one limit entry per axis in declaration order.
     */
    pub fn new(
        axis_space: AxisSpace,
        limits: impl Into<Vec<AxisKinematicLimit>>,
    ) -> Result<Self, KinematicError> {
        let limits = limits.into();
        if limits.len() != axis_space.dimension() {
            return Err(KinematicError::DimensionMismatch {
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
        let limits = vec![AxisKinematicLimit::default(); axis_space.dimension()];
        Self { axis_space, limits }
    }

    /**
     * Start configuring limits by exact axis names.
     */
    pub fn builder(axis_space: AxisSpace) -> AxisKinematicLimitsBuilder {
        AxisKinematicLimitsBuilder::new(axis_space)
    }

    /**
     * Borrow the axis space these limits describe.
     */
    pub fn axis_space(&self) -> &AxisSpace {
        &self.axis_space
    }

    /**
     * Borrow the limit for an axis identifier, if the identifier is in range.
     */
    pub fn get(&self, axis_id: AxisId) -> Option<&AxisKinematicLimit> {
        self.limits.get(axis_id.index())
    }

    /**
     * Borrow every entry in declaration order.
     */
    pub fn as_slice(&self) -> &[AxisKinematicLimit] {
        &self.limits
    }
}

/// Builder for named per-axis kinematic limits with deferred errors.
#[derive(Clone, Debug)]
pub struct AxisKinematicLimitsBuilder {
    axis_space: AxisSpace,
    limits: Vec<Option<AxisKinematicLimit>>,
    error: Option<KinematicError>,
}

impl AxisKinematicLimitsBuilder {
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
     * Assign limits to an exact axis name, retaining the first error.
     */
    pub fn axis(mut self, name: impl Into<String>, limit: AxisKinematicLimit) -> Self {
        if self.error.is_some() {
            return self;
        }
        let name = name.into();
        match self.axis_space.axis_id(&name) {
            Ok(axis_id) if self.limits[axis_id.index()].is_none() => {
                self.limits[axis_id.index()] = Some(limit);
            }
            Ok(_) => self.error = Some(KinematicError::DuplicateAxisName(name)),
            Err(_) => self.error = Some(KinematicError::UnknownAxis(name)),
        }
        self
    }

    /**
     * Finish configuration, leaving unmentioned axes unconstrained.
     */
    pub fn build(self) -> Result<AxisKinematicLimits, KinematicError> {
        if let Some(error) = self.error {
            return Err(error);
        }
        let limits = self
            .limits
            .into_iter()
            .map(|limit| limit.unwrap_or_default())
            .collect();
        Ok(AxisKinematicLimits {
            axis_space: self.axis_space,
            limits,
        })
    }
}
