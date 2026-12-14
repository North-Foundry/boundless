//! Declarative instruction schemas and validated parameter definitions.

mod error;
mod group;
mod instruction;
mod parameter;
mod parameter_builder;
mod selector;

pub use error::SchemaError;
pub use group::{ModalGroupId, ParameterGroupId};
pub use instruction::{InstructionDefinition, InstructionDefinitionBuilder};
pub use parameter::{
    ParameterDefinition, ParameterGroupDefinition, ParameterKind, ParameterValue, ValueError,
};
pub use parameter_builder::Parameter;
pub use selector::InstructionSelector;
