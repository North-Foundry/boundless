use boundless_gcode::{ArgumentError, InstructionError};

/**
 * Convert an argument access failure into a handler error.
 */
pub(super) fn argument_error(error: ArgumentError) -> InstructionError {
    InstructionError::new(
        "boundless.gcode.argument",
        "validated G-code argument could not be read",
    )
    .with_source(error)
}
