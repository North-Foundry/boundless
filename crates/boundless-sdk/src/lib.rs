//! Public API for Boundless coordinate geometry and externally timed movement.
//!
//! The default `simulation` feature adds virtual execution and trace export.
//!
//! ```
//! use std::time::Duration;
//! use boundless_sdk::prelude::*;
//!
//! let axes = AxisSpace::builder().linear("slide").build()?;
//! let path = LinearPath::new(axes.position([-2.0])?, axes.position([6.0])?)?;
//! let movement = TimedMovement::new(path, Duration::from_secs(2))?;
//! let position = movement.position_at(Duration::from_secs(1))?;
//! assert_eq!(position.coordinate("slide")?, 2.0);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
#![forbid(unsafe_code)]

pub mod prelude;

pub use boundless_core::{
    AxisConfig, AxisError, AxisId, AxisKind, AxisSpace, AxisSpaceBuilder, AxisUnit, LinearPath,
    MotionError, Path, Position, TimedMovement, validate_path_sample,
};
pub use boundless_math::{MathError, Point, Scalar, Tolerance, Vector, interpolate_component};

#[cfg(feature = "simulation")]
pub use boundless_sim::{
    ExportError, ExportPaths, Simulation, SimulationBuilder, SimulationError, Trace, TraceMetadata,
    TraceSample,
};
