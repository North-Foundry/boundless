use std::fmt::{Display, Formatter};

use super::error::SchemaError;

/// Generic, instruction-selected parameter-group name.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ParameterGroupId(String);

impl ParameterGroupId {
    /**
     * Validate an application-defined group identifier.
     */
    pub fn new(value: impl Into<String>) -> Result<Self, SchemaError> {
        let value = value.into();
        if valid_group_id(&value) {
            Ok(Self(value))
        } else {
            Err(SchemaError::InvalidGroupId {
                kind: "parameter",
                value,
            })
        }
    }

    /**
     * Borrow the identifier spelling.
     */
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl Display for ParameterGroupId {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

/// Generic modal-group name declared by instruction metadata or a dialect.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ModalGroupId(String);

impl ModalGroupId {
    /**
     * Validate an application-defined modal-group identifier.
     */
    pub fn new(value: impl Into<String>) -> Result<Self, SchemaError> {
        let value = value.into();
        if valid_group_id(&value) {
            Ok(Self(value))
        } else {
            Err(SchemaError::InvalidGroupId {
                kind: "modal",
                value,
            })
        }
    }

    /**
     * Borrow the identifier spelling.
     */
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl Display for ModalGroupId {
    /**
     * Format the value for diagnostics and display.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

/**
 * Validate an application-defined group identifier.
 */
fn valid_group_id(value: &str) -> bool {
    !value.is_empty()
        && value
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || matches!(byte, b'_' | b'-' | b'.'))
}
