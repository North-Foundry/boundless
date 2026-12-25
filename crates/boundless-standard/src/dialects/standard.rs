use boundless_gcode::{Dialect, SchemaError};
use boundless_sdk::{AxisSpace, DistanceMode, motion_context::MotionContext};

use crate::gcode::{G01, G04, G90, G91, ProgrammableCoordinates};

/**
 * Build the conventional G01, G04, G90, and G91 dialect for all machine axes.
 *
 * Axis names must form unique G-code addresses. The initial distance mode is
 * absolute; a feed must be supplied by the program or configured context.
 */
pub fn standard<C: MotionContext>(axes: &AxisSpace) -> Result<Dialect<C>, SchemaError> {
    let coordinates = ProgrammableCoordinates::from_axis_space(axes)
        .map_err(|_| SchemaError::InvalidCoordinates)?;
    standard_with_coordinates(coordinates)
}

/**
 * Build the conventional dialect for an explicit coordinate mapping.
 * The distance-mode group starts in absolute programming.
 */
pub fn standard_with_coordinates<C: MotionContext>(
    coordinates: ProgrammableCoordinates,
) -> Result<Dialect<C>, SchemaError> {
    standard_with_initial_mode(coordinates, DistanceMode::Absolute)
}

/**
 * Build the conventional dialect with an explicit coordinate mapping and
 * initial distance mode.
 */
pub fn standard_with_initial_mode<C: MotionContext>(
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
