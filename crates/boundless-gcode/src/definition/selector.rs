use std::fmt::{Display, Formatter};

use super::error::SchemaError;
use crate::{Address, InstructionCode, NumericLiteral, Word};

/// Declarative instruction selector independent of execution behavior.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum InstructionSelector {
    /// Match a word with this address and exact normalized decimal identifier.
    Code {
        /// Selector address.
        address: Address,
        /// Exact canonical identifier.
        code: InstructionCode,
    },
    /// Match any numeric value at this address as an inline instruction argument.
    Address {
        /// Selector address.
        address: Address,
    },
}

impl InstructionSelector {
    /**
     * Parse an exact-code selector such as `G01`, `G38.2`, or `M36`.
     */
    pub fn exact(selector: impl AsRef<str>) -> Result<Self, SchemaError> {
        let selector = selector.as_ref().trim();
        let split = selector
            .bytes()
            .position(|byte| !byte.is_ascii_alphabetic())
            .unwrap_or(selector.len());
        if split == 0 || split == selector.len() {
            return Err(SchemaError::InvalidSelector(selector.to_owned()));
        }
        let address_text = &selector[..split];
        let number_text = &selector[split..];
        let address = Address::new(address_text).map_err(|source| SchemaError::InvalidAddress {
            value: address_text.to_owned(),
            source,
        })?;
        let literal = NumericLiteral::new(number_text)
            .map_err(|_| SchemaError::InvalidSelector(selector.to_owned()))?;
        let code = InstructionCode::new(literal.canonical())
            .map_err(|_| SchemaError::InvalidSelector(selector.to_owned()))?;
        Ok(Self::Code { address, code })
    }

    /**
     * Create an address selector such as `SA` or `OT`.
     */
    pub fn address(address: impl AsRef<str>) -> Result<Self, SchemaError> {
        let address =
            Address::new(address.as_ref()).map_err(|source| SchemaError::InvalidAddress {
                value: address.as_ref().to_owned(),
                source,
            })?;
        Ok(Self::Address { address })
    }

    /**
     * Borrow the selector address.
     */
    pub fn address_name(&self) -> &Address {
        match self {
            Self::Code { address, .. } | Self::Address { address } => address,
        }
    }

    /**
     * Borrow the exact code when this is an exact-code selector.
     */
    pub fn code(&self) -> Option<&InstructionCode> {
        match self {
            Self::Code { code, .. } => Some(code),
            Self::Address { .. } => None,
        }
    }

    /**
     * Report whether this selector is an address selector.
     */
    pub fn is_address(&self) -> bool {
        matches!(self, Self::Address { .. })
    }

    /**
     * Report whether a parsed word directly selects this instruction.
     */
    pub fn matches(&self, word: &Word) -> bool {
        match self {
            Self::Code { address, code } => {
                word.address() == address && word.value().canonical() == code.as_str()
            }
            Self::Address { address } => word.address() == address,
        }
    }
}

impl Display for InstructionSelector {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Code { address, code } => write!(formatter, "{address}{code}"),
            Self::Address { address } => formatter.write_str(address.as_str()),
        }
    }
}
