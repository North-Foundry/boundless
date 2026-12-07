use super::{AxisKind, AxisUnit};
use crate::AxisError;

/// Immutable name, kind, and unit declaration for one axis.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct AxisConfig {
    name: String,
    kind: AxisKind,
    unit: AxisUnit,
}

impl AxisConfig {
    /**
     * Create a linear axis whose coordinate unit is millimeters.
     */
    pub fn linear(name: impl Into<String>) -> Self {
        Self::new(name, AxisKind::Linear, AxisUnit::Millimeters)
    }

    /**
     * Create a rotary axis whose coordinate unit is degrees.
     */
    pub fn rotary(name: impl Into<String>) -> Self {
        Self::new(name, AxisKind::Rotary, AxisUnit::Degrees)
    }

    /**
     * Create a generic axis with an application-defined unit symbol.
     */
    pub fn generic(name: impl Into<String>, unit: impl Into<String>) -> Result<Self, AxisError> {
        Ok(Self::new(name, AxisKind::Generic, AxisUnit::custom(unit)?))
    }

    /**
     * Create an axis declaration with an explicit kind and unit.
     */
    pub fn new(name: impl Into<String>, kind: AxisKind, unit: AxisUnit) -> Self {
        let name = name.into();
        Self { name, kind, unit }
    }

    /**
     * Borrow the exact case-sensitive axis name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }

    /**
     * Report whether the declaration's name is valid for an axis space.
     */
    pub(super) fn validate(&self) -> Result<(), AxisError> {
        super::error::validate_name(&self.name)?;
        self.unit.validate()
    }

    /**
     * Return the declared semantic category.
     */
    pub fn kind(&self) -> AxisKind {
        self.kind
    }

    /**
     * Borrow the declared coordinate unit.
     */
    pub fn unit(&self) -> &AxisUnit {
        &self.unit
    }
}
