use std::fmt::{Display, Formatter};

use thiserror::Error;

use crate::{Address, AddressError, ParameterGroupDefinition, ParameterValue};

/// Whether a bound argument was written in the block or supplied by a schema default.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArgumentOrigin {
    /// The value appeared explicitly in source.
    Explicit,
    /// The value came from a validated parameter default.
    Default,
}

impl Display for ArgumentOrigin {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::Explicit => "explicit",
            Self::Default => "default",
        })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BoundArgument {
    pub(crate) address: Address,
    pub(crate) value: ParameterValue,
    pub(crate) origin: ArgumentOrigin,
}

/// Validated and bound arguments for one resolved instruction.
///
/// Missing optional parameters are absent. Defaulted values remain distinct
/// from values explicitly written in source.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Arguments {
    values: Vec<BoundArgument>,
    inline: Option<ParameterValue>,
    groups: Vec<ParameterGroupDefinition>,
}

impl Arguments {
    /**
     * Create validated arguments from bound values, an inline selector value,
     * and the declared parameter groups.
     */
    pub(crate) fn new(
        values: Vec<BoundArgument>,
        inline: Option<ParameterValue>,
        groups: Vec<ParameterGroupDefinition>,
    ) -> Self {
        Self {
            values,
            inline,
            groups,
        }
    }

    /**
     * Report whether the instruction has no bound values or inline argument.
     */
    pub fn is_empty(&self) -> bool {
        self.values.is_empty() && self.inline.is_none()
    }

    /**
     * Iterate over bound values in parameter declaration order.
     */
    pub fn iter(&self) -> impl Iterator<Item = (&Address, ParameterValue, ArgumentOrigin)> {
        self.values
            .iter()
            .map(|argument| (&argument.address, argument.value, argument.origin))
    }

    /**
     * Borrow a bound value by normalized address.
     */
    pub fn value(&self, address: &Address) -> Option<ParameterValue> {
        self.values
            .iter()
            .find(|argument| &argument.address == address)
            .map(|argument| argument.value)
    }

    /**
     * Return where a bound value came from, if present.
     */
    pub fn origin(&self, address: &Address) -> Option<ArgumentOrigin> {
        self.values
            .iter()
            .find(|argument| &argument.address == address)
            .map(|argument| argument.origin)
    }

    /**
     * Report whether a value was written explicitly in source.
     */
    pub fn is_provided(&self, address: &Address) -> bool {
        self.origin(address) == Some(ArgumentOrigin::Explicit)
    }

    /**
     * Require a decimal value for an address.
     */
    pub fn decimal(&self, address: impl AsRef<str>) -> Result<f64, ArgumentError> {
        let address = lookup_address(address.as_ref())?;
        match self.value(&address) {
            Some(ParameterValue::Decimal(value)) => Ok(value),
            Some(value) => Err(ArgumentError::WrongKind {
                address,
                expected: "decimal",
                actual: value.kind().label(),
            }),
            None => Err(ArgumentError::Missing(address)),
        }
    }

    /**
     * Return an optional decimal value for an address.
     */
    pub fn optional_decimal(&self, address: impl AsRef<str>) -> Result<Option<f64>, ArgumentError> {
        let address = lookup_address(address.as_ref())?;
        match self.value(&address) {
            Some(ParameterValue::Decimal(value)) => Ok(Some(value)),
            Some(value) => Err(ArgumentError::WrongKind {
                address,
                expected: "decimal",
                actual: value.kind().label(),
            }),
            None => Ok(None),
        }
    }

    /**
     * Require an exact integer value for an address.
     */
    pub fn integer(&self, address: impl AsRef<str>) -> Result<i64, ArgumentError> {
        let address = lookup_address(address.as_ref())?;
        match self.value(&address) {
            Some(ParameterValue::Integer(value)) => Ok(value),
            Some(value) => Err(ArgumentError::WrongKind {
                address,
                expected: "integer",
                actual: value.kind().label(),
            }),
            None => Err(ArgumentError::Missing(address)),
        }
    }

    /**
     * Return an optional exact integer value for an address.
     */
    pub fn optional_integer(&self, address: impl AsRef<str>) -> Result<Option<i64>, ArgumentError> {
        let address = lookup_address(address.as_ref())?;
        match self.value(&address) {
            Some(ParameterValue::Integer(value)) => Ok(Some(value)),
            Some(value) => Err(ArgumentError::WrongKind {
                address,
                expected: "integer",
                actual: value.kind().label(),
            }),
            None => Ok(None),
        }
    }

    /**
     * Return the address-selector inline value, if present.
     */
    pub fn inline_value(&self) -> Option<ParameterValue> {
        self.inline
    }

    /**
     * Require the inline value as a decimal.
     */
    pub fn inline_decimal(&self) -> Result<f64, ArgumentError> {
        self.inline
            .map(ParameterValue::as_decimal)
            .ok_or(ArgumentError::MissingInlineValue)
    }

    /**
     * Require the inline value as an exact integer.
     */
    pub fn inline_integer(&self) -> Result<i64, ArgumentError> {
        match self.inline {
            Some(ParameterValue::Integer(value)) => Ok(value),
            Some(ParameterValue::Decimal(_)) => Err(ArgumentError::WrongInlineKind {
                expected: "integer",
                actual: "decimal",
            }),
            None => Err(ArgumentError::MissingInlineValue),
        }
    }

    /**
     * Return a generic parameter group by identifier.
     */
    pub fn group(&self, id: impl AsRef<str>) -> Result<ArgumentGroup, ArgumentError> {
        let id = id.as_ref();
        let group = self
            .groups
            .iter()
            .find(|group| group.id().as_str() == id)
            .ok_or_else(|| ArgumentError::UnknownGroup(id.to_owned()))?;
        let entries = group
            .addresses()
            .iter()
            .filter_map(|address| {
                self.values
                    .iter()
                    .find(|argument| &argument.address == address)
                    .map(|argument| GroupArgument {
                        address: argument.address.clone(),
                        value: argument.value,
                        origin: argument.origin,
                    })
            })
            .collect();
        Ok(ArgumentGroup {
            id: id.to_owned(),
            entries,
        })
    }
}

/**
 * Normalize and validate an argument lookup address.
 */
fn lookup_address(value: &str) -> Result<Address, ArgumentError> {
    Address::new(value).map_err(|source| ArgumentError::InvalidAddress {
        value: value.to_owned(),
        source,
    })
}

/// One bound entry of a named parameter group.
#[derive(Clone, Debug, PartialEq)]
pub struct GroupArgument {
    address: Address,
    value: ParameterValue,
    origin: ArgumentOrigin,
}

impl GroupArgument {
    /**
     * Borrow the parameter address.
     */
    pub fn address(&self) -> &Address {
        &self.address
    }

    /**
     * Return the typed value.
     */
    pub fn value(&self) -> ParameterValue {
        self.value
    }

    /**
     * Return where the value came from.
     */
    pub fn origin(&self) -> ArgumentOrigin {
        self.origin
    }
}

/// Bound values belonging to one declared parameter group.
#[derive(Clone, Debug, PartialEq)]
pub struct ArgumentGroup {
    id: String,
    entries: Vec<GroupArgument>,
}

impl ArgumentGroup {
    /**
     * Borrow the group identifier.
     */
    pub fn id(&self) -> &str {
        &self.id
    }

    /**
     * Iterate over the group members that have bound values.
     */
    pub fn iter(&self) -> impl Iterator<Item = &GroupArgument> {
        self.entries.iter()
    }

    /**
     * Return the number of bound group members.
     */
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /**
     * Report whether no group member has a bound value.
     */
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

/// Failed typed access to validated arguments.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum ArgumentError {
    /// A required value is absent.
    #[error("missing argument for address {0}")]
    Missing(Address),
    /// The requested address was invalid.
    #[error("invalid argument address {value:?}: {source}")]
    InvalidAddress {
        /// Rejected text.
        value: String,
        /// Address validation failure.
        #[source]
        source: AddressError,
    },
    /// A value was bound with a different scalar kind.
    #[error("argument {address} is {actual}, not {expected}")]
    WrongKind {
        /// Parameter address.
        address: Address,
        /// Requested category.
        expected: &'static str,
        /// Actual category.
        actual: &'static str,
    },
    /// No parameter group has this identifier.
    #[error("unknown parameter group: {0}")]
    UnknownGroup(String),
    /// The inline argument has the wrong scalar category.
    #[error("inline argument is {actual}, not {expected}")]
    WrongInlineKind {
        /// Requested category.
        expected: &'static str,
        /// Actual category.
        actual: &'static str,
    },
    /// The instruction's address selector supplied no numeric argument.
    #[error("address-selector instruction has no inline numeric argument")]
    MissingInlineValue,
}
