use std::collections::HashSet;

use super::error::SchemaError;
use super::group::{ModalGroupId, ParameterGroupId};
use super::parameter::{ParameterDefinition, ParameterGroupDefinition, ParameterKind};
use super::parameter_builder::Parameter;
use super::selector::InstructionSelector;
use crate::Address;

/// Complete declarative metadata for one instruction implementation.
#[derive(Clone, Debug, PartialEq)]
pub struct InstructionDefinition {
    selector: InstructionSelector,
    parameters: Vec<ParameterDefinition>,
    parameter_groups: Vec<ParameterGroupDefinition>,
    modal_group: Option<ModalGroupId>,
    implicit_modal: bool,
    inline_kind: Option<ParameterKind>,
    description: Option<String>,
    execution_priority: i32,
}

impl InstructionDefinition {
    /**
     * Start an exact-code instruction definition.
     */
    pub fn builder(selector: impl AsRef<str>) -> InstructionDefinitionBuilder {
        InstructionDefinitionBuilder::new(InstructionSelector::exact(selector))
    }

    /**
     * Start an address-selector instruction definition.
     */
    pub fn address(selector: impl AsRef<str>) -> InstructionDefinitionBuilder {
        InstructionDefinitionBuilder::new(InstructionSelector::address(selector))
    }

    /**
     * Borrow the selector.
     */
    pub fn selector(&self) -> &InstructionSelector {
        &self.selector
    }

    /**
     * Borrow parameters in declaration order.
     */
    pub fn parameters(&self) -> &[ParameterDefinition] {
        &self.parameters
    }

    /**
     * Find a parameter definition by normalized address.
     */
    pub fn parameter(&self, address: &Address) -> Option<&ParameterDefinition> {
        self.parameters
            .iter()
            .find(|parameter| parameter.address() == address)
    }

    /**
     * Borrow declared parameter groups in declaration order.
     */
    pub fn parameter_groups(&self) -> &[ParameterGroupDefinition] {
        &self.parameter_groups
    }

    /**
     * Find a parameter group by identifier.
     */
    pub fn parameter_group(&self, id: &ParameterGroupId) -> Option<&ParameterGroupDefinition> {
        self.parameter_groups.iter().find(|group| group.id() == id)
    }

    /**
     * Borrow the optional modal-group identifier.
     */
    pub fn modal_group(&self) -> Option<&ModalGroupId> {
        self.modal_group.as_ref()
    }

    /**
     * Report whether the active instruction may be invoked implicitly.
     */
    pub fn implicit_modal(&self) -> bool {
        self.implicit_modal
    }

    /**
     * Borrow the scalar kind for an address-selector's inline argument.
     */
    pub fn inline_kind(&self) -> Option<ParameterKind> {
        self.inline_kind
    }

    /**
     * Borrow the optional human-readable description.
     */
    pub fn description(&self) -> Option<&str> {
        self.description.as_deref()
    }

    /**
     * Return the deterministic execution-order priority.
     */
    pub fn execution_priority(&self) -> i32 {
        self.execution_priority
    }
}

/// Builder for declarative instruction metadata.
#[derive(Clone, Debug)]
pub struct InstructionDefinitionBuilder {
    selector: Result<InstructionSelector, SchemaError>,
    parameters: Vec<Parameter>,
    group_order: Vec<ParameterGroupId>,
    modal_group: Option<Result<ModalGroupId, SchemaError>>,
    implicit_modal: bool,
    inline_kind: Option<ParameterKind>,
    inline_explicit: bool,
    description: Option<String>,
    execution_priority: i32,
    error: Option<SchemaError>,
}

impl InstructionDefinitionBuilder {
    /**
     * Create an instruction-definition builder for one selector.
     */
    fn new(selector: Result<InstructionSelector, SchemaError>) -> Self {
        Self {
            selector,
            parameters: Vec::new(),
            group_order: Vec::new(),
            modal_group: None,
            implicit_modal: false,
            inline_kind: None,
            inline_explicit: false,
            description: None,
            execution_priority: 0,
            error: None,
        }
    }

    /**
     * Set a human-readable description.
     */
    pub fn description(mut self, description: impl Into<String>) -> Self {
        self.description = Some(description.into());
        self
    }

    /**
     * Append a parameter declaration.
     */
    pub fn parameter(mut self, parameter: Parameter) -> Self {
        self.parameters.push(parameter);
        self
    }

    /**
     * Append a dynamically generated parameter group in declaration order.
     */
    pub fn parameter_group(
        mut self,
        id: impl AsRef<str>,
        parameters: impl IntoIterator<Item = Parameter>,
    ) -> Self {
        let id = match ParameterGroupId::new(id.as_ref()) {
            Ok(id) => id,
            Err(error) => {
                self.remember(error);
                return self;
            }
        };
        if self.group_order.contains(&id) {
            self.remember(SchemaError::DuplicateParameterGroup(id.to_string()));
            return self;
        }
        self.group_order.push(id.clone());
        let before = self.parameters.len();
        for parameter in parameters {
            self.parameters.push(parameter.with_group(id.clone()));
        }
        if self.parameters.len() == before {
            self.remember(SchemaError::EmptyParameterGroup(id.to_string()));
        }
        self
    }

    /**
     * Assign this instruction to a modal group.
     */
    pub fn modal_group(mut self, id: impl AsRef<str>) -> Self {
        self.modal_group = Some(ModalGroupId::new(id.as_ref()));
        self
    }

    /**
     * Allow implicit invocation while this instruction is active in its modal group.
     */
    pub fn implicit_modal(mut self) -> Self {
        self.implicit_modal = true;
        self
    }

    /**
     * Declare the inline argument of an address selector as an exact integer.
     */
    pub fn inline_integer(mut self) -> Self {
        self.inline_kind = Some(ParameterKind::integer());
        self.inline_explicit = true;
        self
    }

    /**
     * Declare the inline argument of an address selector as a decimal.
     */
    pub fn inline_decimal(mut self) -> Self {
        self.inline_kind = Some(ParameterKind::decimal());
        self.inline_explicit = true;
        self
    }

    /**
     * Set the deterministic execution-order priority; lower values run first.
     */
    pub fn execution_priority(mut self, priority: i32) -> Self {
        self.execution_priority = priority;
        self
    }

    /**
     * Validate all declarations and finish the immutable definition.
     */
    pub fn build(self) -> Result<InstructionDefinition, SchemaError> {
        if let Some(error) = self.error {
            return Err(error);
        }
        let selector = self.selector?;
        let inline_kind = match (&selector, self.inline_kind) {
            (InstructionSelector::Address { .. }, None) => Some(ParameterKind::decimal()),
            (InstructionSelector::Address { .. }, Some(kind)) => Some(kind),
            (InstructionSelector::Code { .. }, None) => None,
            (InstructionSelector::Code { .. }, Some(_)) if self.inline_explicit => {
                return Err(SchemaError::InlineArgumentOnExactSelector);
            }
            (InstructionSelector::Code { .. }, Some(_)) => None,
        };
        let modal_group = match self.modal_group {
            Some(Ok(group)) => Some(group),
            Some(Err(error)) => return Err(error),
            None => None,
        };
        if self.implicit_modal && modal_group.is_none() {
            return Err(SchemaError::ImplicitModalWithoutGroup);
        }

        let mut parameters = Vec::with_capacity(self.parameters.len());
        let mut addresses = HashSet::with_capacity(self.parameters.len());
        for parameter in self.parameters {
            let group = parameter.declared_group();
            let parameter = parameter.into_definition(group)?;
            let address = parameter.address().clone();
            if address == *selector.address_name() {
                return Err(SchemaError::ParameterConflictsWithSelector { address });
            }
            if !addresses.insert(address.clone()) {
                return Err(SchemaError::DuplicateParameter { address });
            }
            parameters.push(parameter);
        }

        let mut parameter_groups = Vec::with_capacity(self.group_order.len());
        for id in self.group_order {
            let addresses: Vec<Address> = parameters
                .iter()
                .filter(|parameter| parameter.group() == Some(&id))
                .map(|parameter| parameter.address().clone())
                .collect();
            if addresses.is_empty() {
                return Err(SchemaError::EmptyParameterGroup(id.to_string()));
            }
            parameter_groups.push(ParameterGroupDefinition::new(id, addresses));
        }

        Ok(InstructionDefinition {
            selector,
            parameters,
            parameter_groups,
            modal_group,
            implicit_modal: self.implicit_modal,
            inline_kind,
            description: self.description,
            execution_priority: self.execution_priority,
        })
    }

    /**
     * Retain the first deferred definition validation error.
     */
    fn remember(&mut self, error: SchemaError) {
        if self.error.is_none() {
            self.error = Some(error);
        }
    }
}
