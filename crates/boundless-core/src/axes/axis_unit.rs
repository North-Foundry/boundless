use std::fmt::{Display, Formatter};

use super::AxisError;

/// Display unit label for coordinates on one axis.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum AxisUnit {
    /// Millimeters, the default unit for linear axes.
    Millimeters,
    /// Degrees, the default unit for rotary axes.
    Degrees,
    /// Application-defined unit symbol.
    Custom(String),
}

impl AxisUnit {
    /**
     * Create an application-defined unit with the given symbol.
     */
    pub fn custom(symbol: impl Into<String>) -> Result<Self, AxisError> {
        let symbol = symbol.into();
        if symbol.is_empty() || symbol.trim() != symbol || symbol.chars().any(char::is_control) {
            return Err(AxisError::InvalidUnitSymbol);
        }
        Ok(Self::Custom(symbol))
    }

    /**
     * Return an application-defined unit symbol, if this unit is custom.
     */
    pub fn symbol(&self) -> Option<&str> {
        match self {
            Self::Custom(symbol) => Some(symbol),
            _ => None,
        }
    }

    /**
     * Validate symbols even when the public custom variant is constructed
     * directly instead of through `custom`.
     */
    pub(super) fn validate(&self) -> Result<(), AxisError> {
        if let Self::Custom(symbol) = self
            && (symbol.is_empty()
                || symbol.trim() != symbol
                || symbol.chars().any(char::is_control))
        {
            return Err(AxisError::InvalidUnitSymbol);
        }
        Ok(())
    }
}

impl Display for AxisUnit {
    /**
     * Format the unit using its compact coordinate symbol.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Millimeters => formatter.write_str("mm"),
            Self::Degrees => formatter.write_str("deg"),
            Self::Custom(symbol) => formatter.write_str(symbol),
        }
    }
}
