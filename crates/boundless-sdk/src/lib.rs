//! Public API for Boundless coordinate geometry, motion planning and interpolation.
//!
//! The default `simulation` feature adds virtual execution and trace export.
//!
//! ```
//! use std::time::Duration;
//! use boundless_sdk::prelude::*;
//!
//! let axes = AxisSpace::builder().linear("slide").build()?;
//! let movement = MotionPlanner::new().plan_linear(
//!     axes.position([-2.0])?,
//!     axes.position([6.0])?,
//!     FeedRate::millimeters_per_second(4.0)?,
//! )?;
//! let position = movement.position_at(Duration::from_secs(1))?;
//! assert_eq!(position.coordinate("slide")?, 2.0);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
#![forbid(unsafe_code)]

pub mod prelude;

pub use boundless_core::{
    AxisConfig, AxisError, AxisId, AxisKind, AxisSpace, AxisSpaceBuilder, AxisUnit,
    CommandedVelocity, EuclideanMetric, FeedRate, FeedRateError, FeedUnit, LinearPath, MetricError,
    MotionError, MotionPlanner, MotionTiming, Path, PathLength, PathMetric, PathVelocity,
    PlanningError, Position, TimedMovement, validate_path_sample,
};
pub use boundless_math::{MathError, Point, Scalar, Tolerance, Vector, interpolate_component};

#[cfg(feature = "simulation")]
pub use boundless_sim::{
    ExportError, ExportPaths, Simulation, SimulationBuilder, SimulationError, Trace, TraceMetadata,
    TraceMovement, TraceSample,
};
