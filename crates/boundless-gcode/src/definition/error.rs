use thiserror::Error;

use super::group::ModalGroupId;
use crate::{Address, AddressError};

/// Invalid instruction or dialect declaration.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum SchemaError {
    /// An instruction was configured with invalid coordinates.
    #[error("invalid coordinates")]
    InvalidCoordinates,
    /// A replacement selector was not registered.
    #[error("unknown replacement instruction: {0}")]
    UnknownReplacement(String),
    /// A word address was invalid.
    #[error("invalid address {value:?}: {source}")]
    InvalidAddress {
        /// Rejected text.
        value: String,
        /// Address validation failure.
        #[source]
        source: AddressError,
    },
    /// An instruction selector string was invalid.
    #[error("invalid instruction selector: {0:?}")]
    InvalidSelector(String),
    /// A parameter or modal group identifier was invalid.
    #[error("invalid {kind} group identifier: {value:?}")]
    InvalidGroupId {
        /// Identifier category.
        kind: &'static str,
        /// Rejected text.
        value: String,
    },
    /// Two parameters declared the same address.
    #[error("duplicate parameter address: {address}")]
    DuplicateParameter {
        /// Repeated address.
        address: Address,
    },
    /// A parameter used the instruction's selector address.
    #[error("parameter address {address} conflicts with the instruction selector")]
    ParameterConflictsWithSelector {
        /// Conflicting address.
        address: Address,
    },
    /// A parameter default was invalid for its declared kind.
    #[error("invalid default for parameter {address}: {message}")]
    InvalidDefault {
        /// Parameter address.
        address: String,
        /// Validation detail.
        message: String,
    },
    /// A parameter range was malformed.
    #[error("invalid range for parameter {address}: {message}")]
    InvalidRange {
        /// Parameter address.
        address: String,
        /// Validation detail.
        message: String,
    },
    /// A parameter cannot be required and defaulted.
    #[error("parameter {address} cannot be required and have a default")]
    RequiredParameterWithDefault {
        /// Parameter address.
        address: String,
    },
    /// An exact-code selector cannot declare an inline argument.
    #[error("exact-code selectors do not have an inline numeric argument")]
    InlineArgumentOnExactSelector,
    /// Implicit invocation was requested without a modal group.
    #[error("implicit modal invocation requires a modal group")]
    ImplicitModalWithoutGroup,
    /// A parameter builder received incompatible configuration methods.
    #[error("invalid parameter definition: {0}")]
    InvalidParameterDefinition(String),
    /// A parameter group was declared twice.
    #[error("duplicate parameter group: {0}")]
    DuplicateParameterGroup(String),
    /// A parameter group contained no parameters.
    #[error("parameter group {0} must contain at least one parameter")]
    EmptyParameterGroup(String),
    /// A dialect has no name.
    #[error("a dialect name must be nonempty")]
    EmptyDialectName,
    /// Two instructions declared the same selector.
    #[error("duplicate instruction selector: {0}")]
    DuplicateSelector(String),
    /// An exact-code selector and an address selector overlap.
    #[error("instruction selectors are ambiguous at address {0}")]
    AmbiguousSelector(Address),
    /// Instructions in one modal group disagree about implicit invocation.
    #[error("instructions in modal group {0} disagree about implicit invocation")]
    ModalGroupPolicyConflict(ModalGroupId),
    /// A modal initial instruction was not registered.
    #[error("modal initial instruction is not registered: {0}")]
    UnknownInitialInstruction(String),
    /// A modal initial instruction has no modal group.
    #[error("instruction {0} cannot be a modal initial instruction because it has no group")]
    InitialInstructionWithoutGroup(String),
    /// More than one initial instruction was supplied for a group.
    #[error("modal group {0} already has an initial instruction")]
    DuplicateInitialInstruction(ModalGroupId),
    /// An explicit modal group conflicts with its instructions.
    #[error("modal group {0} conflicts with an instruction declaration")]
    ConflictingModalGroup(ModalGroupId),
}
