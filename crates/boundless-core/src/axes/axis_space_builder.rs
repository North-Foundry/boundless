use std::collections::HashSet;

use super::{AxisConfig, AxisError, AxisKind, AxisSpace, AxisUnit};

/// Append-only builder for an immutable ordered axis space.
#[derive(Clone, Debug, Default)]
pub struct AxisSpaceBuilder {
    axes: Vec<AxisConfig>,
    error: Option<AxisError>,
}

impl AxisSpaceBuilder {
    /**
     * Create an empty builder.
     */
    pub fn new() -> Self {
        Self::default()
    }

    /**
     * Append a preconfigured axis, preserving declaration order.
     */
    pub fn axis(mut self, axis: AxisConfig) -> Self {
        self.axes.push(axis);
        self
    }

    /**
     * Append a linear axis in millimeters.
     */
    pub fn linear(self, name: impl Into<String>) -> Self {
        self.push(AxisConfig::linear(name))
    }

    /**
     * Append a rotary axis in degrees.
     */
    pub fn rotary(self, name: impl Into<String>) -> Self {
        self.push(AxisConfig::rotary(name))
    }

    /**
     * Append a generic axis with its application-defined unit.
     */
    pub fn generic(self, name: impl Into<String>, unit: impl Into<String>) -> Self {
        match AxisUnit::custom(unit) {
            Ok(unit) => self.push(AxisConfig::new(name, AxisKind::Generic, unit)),
            Err(error) => self.fail(error),
        }
    }

    /**
     * Validate unique names and finish the immutable axis space.
     */
    pub fn build(self) -> Result<AxisSpace, AxisError> {
        if let Some(error) = self.error {
            return Err(error);
        }
        if self.axes.is_empty() {
            return Err(AxisError::EmptyAxisSpace);
        }
        let mut names = HashSet::with_capacity(self.axes.len());
        for axis in &self.axes {
            axis.validate()?;
            if !names.insert(axis.name()) {
                return Err(AxisError::DuplicateAxisName(axis.name().to_owned()));
            }
        }
        Ok(AxisSpace::from_axes(self.axes))
    }

    /**
     * Append a valid declaration or retain the first deferred validation error.
     */
    fn push(mut self, axis: AxisConfig) -> Self {
        if self.error.is_none() {
            self.axes.push(axis);
        }
        self
    }

    /**
     * Preserve the first invalid declaration until the final build call.
     */
    fn fail(mut self, error: AxisError) -> Self {
        if self.error.is_none() {
            self.error = Some(error);
        }
        self
    }
}
