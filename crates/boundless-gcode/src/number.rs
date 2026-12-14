use std::fmt::{Display, Formatter};

use thiserror::Error;

/// Invalid numeric literal or exact numeric conversion.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum NumberError {
    /// The literal contained no digits.
    #[error("numeric literal {0:?} must contain at least one digit")]
    Empty(String),
    /// The literal did not match the supported decimal grammar.
    #[error("invalid decimal literal: {0:?}")]
    Invalid(String),
    /// The decimal magnitude is outside the finite floating-point range.
    #[error("numeric literal {0:?} is not finite when represented as a scalar")]
    Unrepresentable(String),
    /// A fractional value was supplied where an exact integer is required.
    #[error("numeric literal {0:?} is not an exact integer")]
    NotInteger(String),
    /// An exact integer is outside the signed 64-bit range.
    #[error("integer literal {0:?} is outside the signed 64-bit range")]
    IntegerOutOfRange(String),
}

/// A decimal literal preserving its source spelling and exact normalized identity.
#[derive(Clone, Debug, PartialEq)]
pub struct NumericLiteral {
    raw: String,
    canonical: String,
    integer_digits: String,
    fraction_digits: String,
    negative: bool,
    value: f64,
}

impl NumericLiteral {
    /**
     * Validate and retain a decimal literal without scientific notation.
     */
    pub fn new(raw: impl Into<String>) -> Result<Self, NumberError> {
        let raw = raw.into();
        let bytes = raw.as_bytes();
        let mut cursor = 0;
        let mut negative = false;
        if let Some(sign @ (b'+' | b'-')) = bytes.first().copied() {
            negative = sign == b'-';
            cursor += 1;
        }
        let integer_start = cursor;
        while bytes.get(cursor).is_some_and(u8::is_ascii_digit) {
            cursor += 1;
        }
        let integer_end = cursor;
        let mut fraction_start = cursor;
        let mut fraction_end = cursor;
        if bytes.get(cursor) == Some(&b'.') {
            cursor += 1;
            fraction_start = cursor;
            while bytes.get(cursor).is_some_and(u8::is_ascii_digit) {
                cursor += 1;
            }
            fraction_end = cursor;
        }
        if cursor != bytes.len() {
            return Err(NumberError::Invalid(raw));
        }
        if integer_end == integer_start && fraction_end == fraction_start {
            return Err(NumberError::Empty(raw));
        }

        let integer_source = &raw[integer_start..integer_end];
        let fraction_source = &raw[fraction_start..fraction_end];
        let trimmed_integer = integer_source.trim_start_matches('0');
        let integer_digits = if trimmed_integer.is_empty() {
            "0".to_owned()
        } else {
            trimmed_integer.to_owned()
        };
        let fraction_digits = fraction_source.trim_end_matches('0').to_owned();
        let zero = integer_digits == "0" && fraction_digits.is_empty();
        let negative = negative && !zero;

        let mut canonical = String::new();
        if negative {
            canonical.push('-');
        }
        canonical.push_str(&integer_digits);
        if !fraction_digits.is_empty() {
            canonical.push('.');
            canonical.push_str(&fraction_digits);
        }
        let value = canonical
            .parse::<f64>()
            .map_err(|_| NumberError::Unrepresentable(raw.clone()))?;
        if !value.is_finite() {
            return Err(NumberError::Unrepresentable(raw));
        }
        Ok(Self {
            raw,
            canonical,
            integer_digits,
            fraction_digits,
            negative,
            value,
        })
    }

    /**
     * Borrow the exact source spelling.
     */
    pub fn raw(&self) -> &str {
        &self.raw
    }

    /**
     * Borrow the normalized decimal identity.
     */
    pub fn canonical(&self) -> &str {
        &self.canonical
    }

    /**
     * Return the finite scalar representation.
     */
    pub fn value(&self) -> f64 {
        self.value
    }

    /**
     * Report whether the literal has a negative nonzero sign.
     */
    pub fn is_negative(&self) -> bool {
        self.negative
    }

    /**
     * Convert to an exact signed integer, rejecting fractions and overflow.
     */
    pub fn to_integer(&self) -> Result<i64, NumberError> {
        if !self.fraction_digits.is_empty() {
            return Err(NumberError::NotInteger(self.raw.clone()));
        }
        let magnitude = self
            .integer_digits
            .parse::<u64>()
            .map_err(|_| NumberError::IntegerOutOfRange(self.raw.clone()))?;
        if self.negative {
            if magnitude > (i64::MAX as u64) + 1 {
                return Err(NumberError::IntegerOutOfRange(self.raw.clone()));
            }
            if magnitude == (i64::MAX as u64) + 1 {
                return Ok(i64::MIN);
            }
            Ok(-(magnitude as i64))
        } else {
            i64::try_from(magnitude).map_err(|_| NumberError::IntegerOutOfRange(self.raw.clone()))
        }
    }
}

/// Exact normalized instruction identifier independent of floating-point equality.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct InstructionCode(String);

impl InstructionCode {
    /**
     * Normalize a decimal instruction identifier, preserving significant decimals.
     */
    pub fn new(value: impl AsRef<str>) -> Result<Self, NumberError> {
        let literal = NumericLiteral::new(value.as_ref())?;
        Ok(Self(literal.canonical().to_owned()))
    }

    /**
     * Borrow the normalized spelling.
     */
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl Display for InstructionCode {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}
