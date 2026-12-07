use std::fmt::{Display, Formatter};

/// Semantic category of a configured coordinate axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AxisKind {
    /// A linear coordinate, measured in millimeters by default.
    Linear,
    /// A rotary coordinate, measured in degrees by default.
    Rotary,
    /// An axis whose meaning is supplied by its application.
    Generic,
}

impl Display for AxisKind {
    /**
     * Format the kind as its stable lowercase name.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::Linear => "linear",
            Self::Rotary => "rotary",
            Self::Generic => "generic",
        })
    }
}
