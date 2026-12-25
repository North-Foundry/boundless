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
//! * [`ProgrammedMotion`], a context backed by the existing Boundless planner
//!   and executor.
//!
//! The handlers use the public SDK [`boundless_sdk::motion_context::MotionContext`]
//! contract.
//!
//! G01 reads only explicit coordinates, resolves them against the previously
//! planned endpoint, preserves omitted absolute coordinates, adds no displacement
//! for omitted incremental coordinates, and queues an owned timed movement. The
//! `F` word is optional and persists across G01 blocks. A missing feed rate is an
//! error; no default is invented.
//!
//! ```
//! use boundless_gcode::{Interpreter, Parser};
//! use boundless_standard::{dialects::standard, gcode::ProgrammedMotion};
//! use boundless_sdk::prelude::*;
//!
//! let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
//! let dialect = standard::<ProgrammedMotion<'static>>(&axes)?;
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
//! use boundless_gcode::Dialect;
//! use boundless_sdk::prelude::*;
//! use boundless_standard::gcode::{G01, G90, ProgrammableCoordinates, ProgrammedMotion};
//!
//! let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
//! let coordinates = ProgrammableCoordinates::from_axis_space(&axes)?;
//! let dialect = Dialect::<ProgrammedMotion<'_>>::builder("machine")
//!     .instruction(G01::new(coordinates)?)
//!     .instruction(G90::new()?)
//!     .initial_instruction("G90")
//!     .build()?;
//! # let _ = dialect;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! The [standard dialect](crate::dialects::standard) starts in G90 absolute
//! mode. Use [`crate::dialects::standard_with_initial_mode`] to choose a
//! different initial mode. When using the generic interpreter directly,
//! apply the dialect’s initial handlers to the context before executing a
//! new session.
//!
//! Mixed linear/rotary axis spaces require an explicit `PathMetric` on the
//! programmed-motion builder because the kernel has no default cross-unit
//! metric. The G01 implementation is unchanged by that configuration.
mod coordinates;
mod diagnostics;
mod g01;
mod g04;
mod g90;
mod g91;
mod programmed_motion;

pub use coordinates::{
    CoordinateError, ProgrammableCoordinate, ProgrammableCoordinates,
    ProgrammableCoordinatesBuilder,
};
pub use g01::G01;
pub use g04::G04;
pub use g90::G90;
pub use g91::G91;
pub use programmed_motion::{ProgrammedMotion, ProgrammedMotionBuilder, ProgrammedMotionError};
