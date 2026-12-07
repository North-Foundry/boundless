//! Axis spaces and externally timed motion interpolation.
#![forbid(unsafe_code)]

mod axes;

pub use axes::{
    AxisConfig, AxisError, AxisId, AxisKind, AxisSpace, AxisSpaceBuilder, AxisUnit, Position,
};
