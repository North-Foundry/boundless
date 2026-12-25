//! Composable standard G-code instructions for Boundless motion.
//!
//! This crate provides reference implementations of G01 linear interpolation,
//! G04 dwell, G90 absolute programming, and G91 incremental programming. It
//! does not claim ISO or RS-274 compliance and deliberately omits G00, arcs,
//! canned cycles, variables, expressions, and macro programming.
//!
//! The generic parser, schemas, resolver, and interpreter remain in
//! `boundless-gcode`. This module supplies:
//!
//! * [`ProgrammableCoordinates`], an explicit mapping from machine axes to
//!   G-code parameter addresses.
//! * [`G01`], whose coordinate schema is generated from that mapping.
//! * [`G04`], a non-modal timed dwell with `P` in decimal seconds.
//! * [`G90`] and [`G91`] distance-mode instructions.
//! * [`MotionContext`], the small capability surface used by those handlers.
//! * [`ProgrammedMotion`], a context backed by the existing Boundless planner
//!   and executor.
//!
//! G01 reads only explicit coordinates, resolves them against the previously
//! planned endpoint, preserves omitted absolute coordinates, adds no displacement
//! for omitted incremental coordinates, and queues an owned timed movement. The
//! `F` word is optional and persists across G01 blocks. A missing feed rate is an
//! error; no default is invented.
//!
//! ```
//! use boundless_gcode::{Interpreter, Parser};
//! use boundless_primitives::gcode::{
//!     standard_dialect, ProgrammableCoordinates, ProgrammedMotion,
//! };
//! use boundless_sdk::prelude::*;
//!
//! let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
//! let coordinates = ProgrammableCoordinates::from_axis_space(&axes)?;
//! let dialect = standard_dialect::<ProgrammedMotion<'static>>(coordinates)?;
//! let mut machine = ProgrammedMotion::new(axes.position([0.0, 0.0])?)?;
//! let program = Parser::new().parse("G90\nG01 X10 Y20 F100\nX30")?;
//! Interpreter::new(&dialect).execute(&program, &mut machine)?;
//! assert_eq!(machine.programmed_position().as_slice(), &[30.0, 20.0]);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! Standard instructions are exposed individually. Compose only the ones a
//! machine supports, optionally alongside proprietary handlers:
//!
//! ```
//! use boundless_primitives::gcode::{
//!     standard_dialect, ProgrammableCoordinates, ProgrammedMotion,
//! };
//! use boundless_sdk::prelude::*;
//!
//! let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
//! let coordinates = ProgrammableCoordinates::from_axis_space(&axes)?;
//! let dialect = standard_dialect::<ProgrammedMotion<'_>>(coordinates)?;
//! # let _ = dialect;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! `standard_dialect` starts in G90 absolute mode. Pair
//! [`standard_dialect_with_initial_mode`] with
//! [`ProgrammedMotionBuilder::distance_mode`] when starting incrementally.
//!
//! Mixed linear/rotary axis spaces require an explicit `PathMetric` on the
//! programmed-motion builder because the kernel has no default cross-unit
//! metric. The G01 implementation is unchanged by that configuration.
mod context;
mod coordinates;
mod diagnostics;
mod g01;
mod g04;
mod g90;
mod g91;

pub use boundless_sdk::DistanceMode;
pub use context::{
    MotionContext, MotionContextError, ProgrammedMotion, ProgrammedMotionBuilder,
    ProgrammedMotionError,
};
pub use coordinates::{
    CoordinateError, ProgrammableCoordinate, ProgrammableCoordinates,
    ProgrammableCoordinatesBuilder,
};
pub use g01::G01;
pub use g04::G04;
pub use g90::G90;
pub use g91::G91;

use boundless_gcode::{Dialect, SchemaError};

/// Build the minimal standard dialect with G01, G04, G90, and G91.
///
/// The distance-mode group starts in G90 absolute programming. Coordinated
/// linear motion still requires a configured feed rate or an `F` value.
pub fn standard_dialect<C: MotionContext>(
    coordinates: ProgrammableCoordinates,
) -> Result<Dialect<C>, SchemaError> {
    standard_dialect_with_initial_mode(coordinates, DistanceMode::Absolute)
}

/// Build the minimal standard dialect with an explicit initial distance mode.
///
/// Pair this with [`ProgrammedMotionBuilder::distance_mode`] so the interpreter's
/// modal state and the motion context agree before the first motion block.
pub fn standard_dialect_with_initial_mode<C: MotionContext>(
    coordinates: ProgrammableCoordinates,
    mode: DistanceMode,
) -> Result<Dialect<C>, SchemaError> {
    let initial = match mode {
        DistanceMode::Absolute => "G90",
        DistanceMode::Incremental => "G91",
    };
    Dialect::builder("boundless-standard")
        .instruction(G01::new(coordinates)?)
        .instruction(G04::new()?)
        .instruction(G90::new()?)
        .instruction(G91::new()?)
        .initial_instruction(initial)
        .build()
}
