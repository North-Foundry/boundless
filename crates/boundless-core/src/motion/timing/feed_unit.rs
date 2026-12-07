use std::fmt::{Display, Formatter};

use boundless_math::Scalar;

use crate::AxisUnit;

/// Explicit coordinate and time units for a programmed feed rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FeedUnit {
    MillimetersPerMinute,
    MillimetersPerSecond,
    DegreesPerMinute,
    DegreesPerSecond,
}

impl FeedUnit {
    /**
     * Return the coordinate unit this feed can traverse.
     */
    pub fn coordinate_unit(self) -> AxisUnit {
        match self {
            Self::MillimetersPerMinute | Self::MillimetersPerSecond => AxisUnit::Millimeters,
            Self::DegreesPerMinute | Self::DegreesPerSecond => AxisUnit::Degrees,
        }
    }

    /**
     * Return the number of seconds in the feed's time basis.
     */
    pub(super) fn seconds(self) -> Scalar {
        match self {
            Self::MillimetersPerMinute | Self::DegreesPerMinute => 60.0,
            Self::MillimetersPerSecond | Self::DegreesPerSecond => 1.0,
        }
    }
}

impl Display for FeedUnit {
    /**
     * Format the feed with the stable unit symbol used in traces and the CLI.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::MillimetersPerMinute => "mm/min",
            Self::MillimetersPerSecond => "mm/s",
            Self::DegreesPerMinute => "deg/min",
            Self::DegreesPerSecond => "deg/s",
        })
    }
}
