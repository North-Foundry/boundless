//! Configurable axes and positions in an ordered coordinate space.

mod axis_config;
mod axis_id;
mod axis_kind;
mod axis_limits;
mod axis_space;
mod axis_space_builder;
mod axis_target;
mod axis_unit;
mod distance_mode;
mod error;
mod position;

pub use axis_config::AxisConfig;
pub use axis_id::AxisId;
pub use axis_kind::AxisKind;
pub use axis_limits::{
    AxisLimit, AxisLimitBoundary, AxisLimitViolation, AxisLimits, AxisLimitsBuilder,
    AxisLimitsCheckError, AxisLimitsError,
};
pub use axis_space::AxisSpace;
pub use axis_space_builder::AxisSpaceBuilder;
pub(crate) use axis_target::validate_axis_targets;
pub use axis_target::{AxisTarget, AxisTargetError, resolve_axis_targets};
pub use axis_unit::AxisUnit;
pub use distance_mode::DistanceMode;
pub use error::AxisError;
pub use position::Position;
