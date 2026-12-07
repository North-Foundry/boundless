use boundless_math::Scalar;
use thiserror::Error;

use super::FeedUnit;

/// A positive finite feed with its original unit and a usable per-second value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FeedRate {
    value: Scalar,
    unit: FeedUnit,
}

/// An invalid or incompatible feed value or unit conversion.
#[derive(Clone, Copy, Debug, Error, PartialEq)]
pub enum FeedRateError {
    #[error("feed rate {0} must be finite and positive")]
    InvalidValue(Scalar),
    #[error("feed rate conversion is outside the positive finite scalar range")]
    UnrepresentableConversion,
    #[error("cannot convert feed from {from} to {to}")]
    IncompatibleUnits { from: FeedUnit, to: FeedUnit },
}

impl FeedRate {
    /**
     * Validate the requested value and its conversion to units per second.
     */
    pub fn new(value: Scalar, unit: FeedUnit) -> Result<Self, FeedRateError> {
        if !value.is_finite() || value <= 0.0 {
            return Err(FeedRateError::InvalidValue(value));
        }
        let feed = Self { value, unit };
        if feed.per_second() == 0.0 {
            return Err(FeedRateError::UnrepresentableConversion);
        }
        Ok(feed)
    }

    /**
     * Create a feed measured in millimeters per minute.
     */
    pub fn millimeters_per_minute(value: Scalar) -> Result<Self, FeedRateError> {
        Self::new(value, FeedUnit::MillimetersPerMinute)
    }

    /**
     * Create a feed measured in millimeters per second.
     */
    pub fn millimeters_per_second(value: Scalar) -> Result<Self, FeedRateError> {
        Self::new(value, FeedUnit::MillimetersPerSecond)
    }

    /**
     * Create a feed measured in degrees per minute.
     */
    pub fn degrees_per_minute(value: Scalar) -> Result<Self, FeedRateError> {
        Self::new(value, FeedUnit::DegreesPerMinute)
    }

    /**
     * Create a feed measured in degrees per second.
     */
    pub fn degrees_per_second(value: Scalar) -> Result<Self, FeedRateError> {
        Self::new(value, FeedUnit::DegreesPerSecond)
    }

    /**
     * Return the original numerical request.
     */
    pub fn value(self) -> Scalar {
        self.value
    }

    /**
     * Return the original coordinate and time unit.
     */
    pub fn unit(self) -> FeedUnit {
        self.unit
    }

    /**
     * Return the positive finite rate in the feed's coordinate unit per second.
     */
    pub fn per_second(self) -> Scalar {
        self.value / self.unit.seconds() as Scalar
    }

    /**
     * Express this feed in a compatible unit, checking the numerical range.
     */
    pub fn converted_to(self, unit: FeedUnit) -> Result<Self, FeedRateError> {
        if self.unit.coordinate_unit() != unit.coordinate_unit() {
            return Err(FeedRateError::IncompatibleUnits {
                from: self.unit,
                to: unit,
            });
        }
        if self.unit == unit {
            return Ok(self);
        }
        let value = self.per_second() * unit.seconds() as Scalar;
        if !value.is_finite() || value == 0.0 {
            return Err(FeedRateError::UnrepresentableConversion);
        }
        Self::new(value, unit)
    }
}
