use thiserror::Error;

use super::group::ParameterGroupId;
use crate::{Address, NumberError, NumericLiteral};

/// Scalar type and inclusive bounds for a parameter or inline argument.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ParameterKind {
    /// Finite decimal value with optional inclusive bounds.
    Decimal {
        /// Minimum accepted value, inclusive.
        min: Option<f64>,
        /// Maximum accepted value, inclusive.
        max: Option<f64>,
    },
    /// Exact signed integer with optional inclusive bounds.
    Integer {
        /// Minimum accepted value, inclusive.
        min: Option<i64>,
        /// Maximum accepted value, inclusive.
        max: Option<i64>,
    },
}

impl ParameterKind {
    /**
     * Create an unbounded decimal parameter type.
     */
    pub fn decimal() -> Self {
        Self::Decimal {
            min: None,
            max: None,
        }
    }

    /**
     * Create an unbounded exact-integer parameter type.
     */
    pub fn integer() -> Self {
        Self::Integer {
            min: None,
            max: None,
        }
    }

    /**
     * Return a human-readable scalar category.
     */
    pub fn label(self) -> &'static str {
        match self {
            Self::Decimal { .. } => "decimal",
            Self::Integer { .. } => "integer",
        }
    }

    /**
     * Validate a typed value against this kind and its inclusive bounds.
     */
    pub fn validate(self, value: ParameterValue) -> Result<(), ValueError> {
        match (self, value) {
            (Self::Decimal { min, max }, ParameterValue::Decimal(value)) => {
                if !value.is_finite() {
                    return Err(ValueError::NonFinite);
                }
                if min.is_some_and(|min| value < min) || max.is_some_and(|max| value > max) {
                    return Err(ValueError::OutOfRange {
                        value: value.to_string(),
                        min: min.map(|value| value.to_string()),
                        max: max.map(|value| value.to_string()),
                    });
                }
                Ok(())
            }
            (Self::Integer { min, max }, ParameterValue::Integer(value)) => {
                if min.is_some_and(|min| value < min) || max.is_some_and(|max| value > max) {
                    return Err(ValueError::OutOfRange {
                        value: value.to_string(),
                        min: min.map(|value| value.to_string()),
                        max: max.map(|value| value.to_string()),
                    });
                }
                Ok(())
            }
            (expected, actual) => Err(ValueError::KindMismatch {
                expected: expected.label(),
                actual: actual.kind().label(),
            }),
        }
    }

    /**
     * Convert an exact literal to this kind without truncation.
     */
    pub(crate) fn parse_literal(
        self,
        literal: &NumericLiteral,
    ) -> Result<ParameterValue, ValueError> {
        match self {
            Self::Decimal { .. } => Ok(ParameterValue::Decimal(literal.value())),
            Self::Integer { .. } => literal
                .to_integer()
                .map(ParameterValue::Integer)
                .map_err(ValueError::Number),
        }
    }
}

/// A validated typed parameter value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ParameterValue {
    /// Finite decimal scalar.
    Decimal(f64),
    /// Exact signed integer.
    Integer(i64),
}

impl ParameterValue {
    /**
     * Return the scalar category of this value.
     */
    pub fn kind(self) -> ParameterKind {
        match self {
            Self::Decimal(_) => ParameterKind::decimal(),
            Self::Integer(_) => ParameterKind::integer(),
        }
    }

    /**
     * Return a decimal value or an exact integer converted to a scalar.
     */
    pub fn as_decimal(self) -> f64 {
        match self {
            Self::Decimal(value) => value,
            Self::Integer(value) => value as f64,
        }
    }
}

/// A typed value that does not satisfy its declared parameter kind.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum ValueError {
    /// A finite value was required.
    #[error("parameter value must be finite")]
    NonFinite,
    /// An integer literal was fractional or outside the exact range.
    #[error(transparent)]
    Number(#[from] NumberError),
    /// The value category differs from the declared category.
    #[error("expected a {expected} value, received {actual}")]
    KindMismatch {
        /// Declared category.
        expected: &'static str,
        /// Supplied category.
        actual: &'static str,
    },
    /// The value lies outside its inclusive bounds.
    #[error("value {value} is outside [{}, {}]", min.as_deref().unwrap_or("-inf"), max.as_deref().unwrap_or("inf"))]
    OutOfRange {
        /// Rejected value.
        value: String,
        /// Lower bound.
        min: Option<String>,
        /// Upper bound.
        max: Option<String>,
    },
}

/// Validated declaration for one named parameter address.
#[derive(Clone, Debug, PartialEq)]
pub struct ParameterDefinition {
    address: Address,
    kind: ParameterKind,
    required: bool,
    default: Option<ParameterValue>,
    group: Option<ParameterGroupId>,
}

impl ParameterDefinition {
    /**
     * Borrow the parameter address.
     */
    pub fn address(&self) -> &Address {
        &self.address
    }

    /**
     * Return the declared scalar category and bounds.
     */
    pub fn kind(&self) -> ParameterKind {
        self.kind
    }

    /**
     * Report whether a value must be present without a default.
     */
    pub fn is_required(&self) -> bool {
        self.required
    }

    /**
     * Borrow the validated default value, if configured.
     */
    pub fn default_value(&self) -> Option<ParameterValue> {
        self.default
    }

    /**
     * Borrow the optional parameter-group identifier.
     */
    pub fn group(&self) -> Option<&ParameterGroupId> {
        self.group.as_ref()
    }

    /**
     * Build a validated parameter definition from its checked components.
     */
    pub(super) fn new(
        address: Address,
        kind: ParameterKind,
        required: bool,
        default: Option<ParameterValue>,
        group: Option<ParameterGroupId>,
    ) -> Self {
        Self {
            address,
            kind,
            required,
            default,
            group,
        }
    }
}

/// Ordered set of parameter addresses declared as one generic group.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParameterGroupDefinition {
    id: ParameterGroupId,
    addresses: Vec<Address>,
}

impl ParameterGroupDefinition {
    /**
     * Borrow the group identifier.
     */
    pub fn id(&self) -> &ParameterGroupId {
        &self.id
    }

    /**
     * Borrow member addresses in declaration order.
     */
    pub fn addresses(&self) -> &[Address] {
        &self.addresses
    }

    /**
     * Build a parameter group from validated member addresses.
     */
    pub(super) fn new(id: ParameterGroupId, addresses: Vec<Address>) -> Self {
        Self { id, addresses }
    }
}
