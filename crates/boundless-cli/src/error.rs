use std::{error::Error, fmt};

/**
 * Command-line parsing and validation failure.
 */
#[derive(Debug)]
pub struct ArgumentError(pub(crate) String);

impl fmt::Display for ArgumentError {
    /**
     * Write the user-facing parsing or validation message.
     */
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(&self.0)
    }
}

impl Error for ArgumentError {}
