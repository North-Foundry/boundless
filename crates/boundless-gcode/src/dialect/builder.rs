use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use super::modal::{ModalGroup, ModalGroupInfo, ModalState};
use super::{Dialect, RegisteredInstruction};
use crate::{Instruction, InstructionSelector, ModalGroupId, SchemaError};

/// Dialect composition builder.
pub struct DialectBuilder<C> {
    name: Result<String, SchemaError>,
    instructions: Vec<Arc<dyn Instruction<C>>>,
    modal_groups: Vec<ModalGroup>,
    initial_instructions: Vec<InstructionSelector>,
    error: Option<SchemaError>,
}

impl<C> DialectBuilder<C> {
    /**
     * Declare a modal group by identifier.
     */
    pub(super) fn new(name: impl Into<String>) -> Self {
        let name = name.into();
        Self {
            name: if name.trim().is_empty() {
                Err(SchemaError::EmptyDialectName)
            } else {
                Ok(name)
            },
            instructions: Vec::new(),
            modal_groups: Vec::new(),
            initial_instructions: Vec::new(),
            error: None,
        }
    }

    /**
     * Register a heterogeneous instruction implementation.
     */
    pub fn instruction(mut self, instruction: impl Instruction<C> + 'static) -> Self {
        self.instructions.push(Arc::new(instruction));
        self
    }

    /// Replace the handler registered for exactly this selector.
    /// Missing selectors are rejected when the dialect is built.
    pub fn replace(mut self, instruction: impl Instruction<C> + 'static) -> Self {
        let selector = instruction.definition().selector();
        let mut matches = self
            .instructions
            .iter_mut()
            .filter(|entry| entry.definition().selector() == selector);
        if let Some(entry) = matches.next() {
            if matches.next().is_some() {
                self.remember(SchemaError::DuplicateSelector(selector.to_string()));
            } else {
                *entry = Arc::new(instruction);
            }
        } else {
            let error = SchemaError::UnknownReplacement(selector.to_string());
            self.remember(error);
        }
        self
    }

    /**
     * Register an already shared instruction implementation.
     */
    pub fn instruction_arc(mut self, instruction: Arc<dyn Instruction<C>>) -> Self {
        self.instructions.push(instruction);
        self
    }

    /**
     * Declare or refine a modal group.
     */
    pub fn modal_group(mut self, group: ModalGroup) -> Self {
        self.modal_groups.push(group);
        self
    }

    /**
     * Configure an initial exact-code instruction such as `G90`.
     */
    pub fn initial_instruction(mut self, selector: impl AsRef<str>) -> Self {
        match InstructionSelector::exact(selector.as_ref()) {
            Ok(selector) => self.initial_instructions.push(selector),
            Err(error) => self.remember(error),
        }
        self
    }

    /**
     * Configure an initial selector assembled programmatically.
     */
    pub fn initial_selector(mut self, selector: InstructionSelector) -> Self {
        self.initial_instructions.push(selector);
        self
    }

    /**
     * Validate selectors, modal policy, and initial state; finish the immutable dialect.
     */
    pub fn build(self) -> Result<Dialect<C>, SchemaError> {
        if let Some(error) = self.error {
            return Err(error);
        }
        let name = self.name?;
        let mut instructions = Vec::with_capacity(self.instructions.len());
        let mut selectors = HashMap::with_capacity(self.instructions.len());
        let mut exact = HashMap::new();
        let mut address = HashMap::new();
        let mut selector_addresses = HashSet::new();
        for instruction in self.instructions {
            let definition = instruction.definition().clone();
            let index = instructions.len();
            let selector = definition.selector().clone();
            if selectors.contains_key(&selector) {
                return Err(SchemaError::DuplicateSelector(selector.to_string()));
            }
            selector_addresses.insert(selector.address_name().clone());
            match &selector {
                InstructionSelector::Code {
                    address: selector_address,
                    code,
                } => {
                    if exact
                        .insert((selector_address.clone(), code.clone()), index)
                        .is_some()
                    {
                        return Err(SchemaError::DuplicateSelector(selector.to_string()));
                    }
                }
                InstructionSelector::Address {
                    address: selector_address,
                } => {
                    if address.insert(selector_address.clone(), index).is_some() {
                        return Err(SchemaError::DuplicateSelector(selector.to_string()));
                    }
                }
            }
            selectors.insert(selector, index);
            instructions.push(RegisteredInstruction {
                instruction,
                definition,
            });
        }
        for selector_address in address.keys() {
            if selector_addresses.contains(selector_address)
                && exact
                    .keys()
                    .any(|(exact_address, _)| exact_address == selector_address)
            {
                return Err(SchemaError::AmbiguousSelector(selector_address.clone()));
            }
        }

        let mut groups: Vec<ModalGroupDraft> = Vec::new();
        for group in self.modal_groups {
            let id = group.id?;
            let draft = if let Some(draft) = groups.iter_mut().find(|draft| draft.id == id) {
                draft
            } else {
                groups.push(ModalGroupDraft {
                    id: id.clone(),
                    implicit: None,
                    initial: None,
                });
                groups.last_mut().expect("draft was just pushed")
            };
            if let Some(implicit) = group.implicit {
                if draft.implicit.is_some_and(|existing| existing != implicit) {
                    return Err(SchemaError::ConflictingModalGroup(id));
                }
                draft.implicit = Some(implicit);
            }
        }
        for registered in &instructions {
            let Some(id) = registered.definition.modal_group() else {
                continue;
            };
            let implicit = registered.definition.implicit_modal();
            if let Some(draft) = groups.iter_mut().find(|draft| &draft.id == id) {
                if draft.implicit.is_some_and(|existing| existing != implicit) {
                    return Err(SchemaError::ModalGroupPolicyConflict(id.clone()));
                }
                draft.implicit = Some(implicit);
            } else {
                groups.push(ModalGroupDraft {
                    id: id.clone(),
                    implicit: Some(implicit),
                    initial: None,
                });
            }
        }
        for selector in self.initial_instructions {
            let Some(&index) = selectors.get(&selector) else {
                return Err(SchemaError::UnknownInitialInstruction(selector.to_string()));
            };
            let definition = &instructions[index].definition;
            let Some(group_id) = definition.modal_group() else {
                return Err(SchemaError::InitialInstructionWithoutGroup(
                    selector.to_string(),
                ));
            };
            let draft = groups
                .iter_mut()
                .find(|draft| &draft.id == group_id)
                .expect("instruction modal group has a draft");
            if draft.initial.is_some() {
                return Err(SchemaError::DuplicateInitialInstruction(group_id.clone()));
            }
            draft.initial = Some(selector);
        }
        groups.sort_by(|left, right| left.id.cmp(&right.id));
        let mut initial_state = ModalState::default();
        let mut modal_groups = Vec::with_capacity(groups.len());
        for draft in groups {
            if let Some(initial) = &draft.initial {
                initial_state.set(draft.id.clone(), initial.clone());
            }
            modal_groups.push(ModalGroupInfo {
                id: draft.id,
                implicit: draft.implicit.unwrap_or(false),
                initial: draft.initial,
            });
        }
        Ok(Dialect {
            name,
            instructions,
            selectors,
            exact,
            address,
            selector_addresses,
            modal_groups,
            initial_state,
        })
    }

    /**
     * Retain the first deferred validation error.
     */
    fn remember(&mut self, error: SchemaError) {
        if self.error.is_none() {
            self.error = Some(error);
        }
    }
}

struct ModalGroupDraft {
    id: ModalGroupId,
    implicit: Option<bool>,
    initial: Option<InstructionSelector>,
}
