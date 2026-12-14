use std::fmt::{Display, Formatter};

use thiserror::Error;

/// Canonical case-insensitive ASCII word address.
///
/// Addresses may contain one or more letters. The normalized form is uppercase
/// so `axis` and `AXIS` identify the same word address. Source spans preserve
/// where the original spelling appeared.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Address(String);

/// Invalid word address text.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum AddressError {
    /// No letters were supplied.
    #[error("a word address must contain at least one ASCII letter")]
    Empty,
    /// A character outside ASCII letters was supplied.
    #[error("word address {0:?} must contain only ASCII letters")]
    Invalid(String),
}

impl Address {
    /**
     * Validate and uppercase an ASCII word address.
     */
    pub fn new(value: impl AsRef<str>) -> Result<Self, AddressError> {
        let value = value.as_ref();
        if value.is_empty() {
            return Err(AddressError::Empty);
        }
        if !value.bytes().all(|byte| byte.is_ascii_alphabetic()) {
            return Err(AddressError::Invalid(value.to_owned()));
        }
        Ok(Self(value.to_ascii_uppercase()))
    }

    /**
     * Borrow the normalized uppercase spelling.
     */
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl Display for Address {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

impl AsRef<str> for Address {
    /**
     * Borrow the normalized address text.
     */
    fn as_ref(&self) -> &str {
        &self.0
    }
}

impl std::str::FromStr for Address {
    type Err = AddressError;

    /**
     * Parse the value from string input.
     */
    fn from_str(value: &str) -> Result<Self, Self::Err> {
        Self::new(value)
    }
}
