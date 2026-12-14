use super::error::SchemaError;
use super::group::ParameterGroupId;
use super::parameter::{ParameterDefinition, ParameterKind, ParameterValue};
use crate::Address;

/// Deferred builder for one parameter definition.
#[derive(Clone, Debug)]
pub struct Parameter {
    address: Result<Address, SchemaError>,
    kind: ParameterKind,
    required: bool,
    default: Option<ParameterValue>,
    group: Option<ParameterGroupId>,
    error: Option<String>,
}

impl Parameter {
    /**
     * Declare a decimal parameter address.
     */
    pub fn decimal(address: impl AsRef<str>) -> Self {
        Self::new(address, ParameterKind::decimal())
    }

    /**
     * Declare a decimal parameter from an already validated address.
     */
    pub fn decimal_address(address: Address) -> Self {
        Self {
            address: Ok(address),
            kind: ParameterKind::decimal(),
            required: false,
            default: None,
            group: None,
            error: None,
        }
    }

    /**
     * Declare an exact-integer parameter address.
     */
    pub fn integer(address: impl AsRef<str>) -> Self {
        Self::new(address, ParameterKind::integer())
    }

    /**
     * Create a pending parameter with its declared scalar kind.
     */
    fn new(address: impl AsRef<str>, kind: ParameterKind) -> Self {
        Self {
            address: Address::new(address.as_ref()).map_err(|source| SchemaError::InvalidAddress {
                value: address.as_ref().to_owned(),
                source,
            }),
            kind,
            required: false,
            default: None,
            group: None,
            error: None,
        }
    }

    /**
     * Require an explicit value and reject a default.
     */
    pub fn required(mut self) -> Self {
        self.required = true;
        self
    }

    /**
     * Allow the parameter to be omitted.
     */
    pub fn optional(mut self) -> Self {
        self.required = false;
        self
    }

    /**
     * Supply a finite decimal default and make the parameter optional.
     */
    pub fn default_decimal(mut self, value: f64) -> Self {
        self.default = Some(ParameterValue::Decimal(value));
        self.required = false;
        self
    }

    /**
     * Supply an exact integer default and make the parameter optional.
     */
    pub fn default_integer(mut self, value: i64) -> Self {
        self.default = Some(ParameterValue::Integer(value));
        self.required = false;
        self
    }

    /**
     * Add an inclusive decimal lower bound.
     */
    pub fn min_decimal(mut self, value: f64) -> Self {
        match self.kind {
            ParameterKind::Decimal { max, .. } => {
                self.kind = ParameterKind::Decimal {
                    min: Some(value),
                    max,
                }
            }
            ParameterKind::Integer { .. } => {
                self.remember("min_decimal is only valid for decimal parameters".to_owned())
            }
        }
        self
    }

    /**
     * Add an inclusive decimal upper bound.
     */
    pub fn max_decimal(mut self, value: f64) -> Self {
        match self.kind {
            ParameterKind::Decimal { min, .. } => {
                self.kind = ParameterKind::Decimal {
                    min,
                    max: Some(value),
                }
            }
            ParameterKind::Integer { .. } => {
                self.remember("max_decimal is only valid for decimal parameters".to_owned())
            }
        }
        self
    }

    /**
     * Add an inclusive integer lower bound.
     */
    pub fn min_integer(mut self, value: i64) -> Self {
        match self.kind {
            ParameterKind::Integer { max, .. } => {
                self.kind = ParameterKind::Integer {
                    min: Some(value),
                    max,
                }
            }
            ParameterKind::Decimal { .. } => {
                self.remember("min_integer is only valid for integer parameters".to_owned())
            }
        }
        self
    }

    /**
     * Add an inclusive integer upper bound.
     */
    pub fn max_integer(mut self, value: i64) -> Self {
        match self.kind {
            ParameterKind::Integer { min, .. } => {
                self.kind = ParameterKind::Integer {
                    min,
                    max: Some(value),
                }
            }
            ParameterKind::Decimal { .. } => {
                self.remember("max_integer is only valid for integer parameters".to_owned())
            }
        }
        self
    }

    /**
     * Validate the pending parameter into its final definition.
     */
    pub(super) fn into_definition(
        self,
        group: Option<ParameterGroupId>,
    ) -> Result<ParameterDefinition, SchemaError> {
        if let Some(message) = self.error {
            return Err(SchemaError::InvalidParameterDefinition(message));
        }
        if self.required && self.default.is_some() {
            let address = self.address?;
            return Err(SchemaError::RequiredParameterWithDefault {
                address: address.to_string(),
            });
        }
        let address = self.address?;
        if let Some(default) = self.default {
            self.kind
                .validate(default)
                .map_err(|error| SchemaError::InvalidDefault {
                    address: address.to_string(),
                    message: error.to_string(),
                })?;
        }
        validate_bounds(self.kind).map_err(|message| SchemaError::InvalidRange {
            address: address.to_string(),
            message,
        })?;
        Ok(ParameterDefinition::new(
            address,
            self.kind,
            self.required,
            self.default,
            group,
        ))
    }

    /**
     * Return the parameter group assigned to this pending parameter.
     */
    pub(super) fn declared_group(&self) -> Option<ParameterGroupId> {
        self.group.clone()
    }

    /**
     * Retain the first deferred parameter validation error.
     */
    fn remember(&mut self, message: String) {
        if self.error.is_none() {
            self.error = Some(message);
        }
    }
}

/**
 * Validate inclusive parameter bounds.
 */
fn validate_bounds(kind: ParameterKind) -> Result<(), String> {
    match kind {
        ParameterKind::Decimal { min, max } => {
            if min.is_some_and(|value| !value.is_finite())
                || max.is_some_and(|value| !value.is_finite())
            {
                return Err("decimal bounds must be finite".to_owned());
            }
            if matches!((min, max), (Some(min), Some(max)) if min > max) {
                return Err("decimal minimum exceeds maximum".to_owned());
            }
        }
        ParameterKind::Integer { min, max } => {
            if matches!((min, max), (Some(min), Some(max)) if min > max) {
                return Err("integer minimum exceeds maximum".to_owned());
            }
        }
    }
    Ok(())
}

impl Parameter {
    /**
     * Attach a declared parameter group.
     */
    pub(super) fn with_group(mut self, group: ParameterGroupId) -> Self {
        self.group = Some(group);
        self
    }
}
