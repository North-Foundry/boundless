use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use crate::{
    Address, Block, Instruction, InstructionCode, InstructionDefinition, InstructionSelector,
    ModalGroupId, Word,
};

mod binding;
mod builder;
mod error;
mod modal;
mod resolve;
mod resolved;

pub use builder::DialectBuilder;
pub use error::{ResolveError, ResolveErrorKind};
pub use modal::{ModalGroup, ModalGroupInfo, ModalState};
pub use resolved::{InvocationOrigin, ResolvedBlock, ResolvedInstruction};

use self::resolve::resolve_block as resolve_block_impl;

struct RegisteredInstruction<C> {
    instruction: Arc<dyn Instruction<C>>,
    definition: InstructionDefinition,
}

/// Immutable composition of instruction implementations, selectors, and modal policy.
pub struct Dialect<C> {
    name: String,
    instructions: Vec<RegisteredInstruction<C>>,
    selectors: HashMap<InstructionSelector, usize>,
    exact: HashMap<(Address, InstructionCode), usize>,
    address: HashMap<Address, usize>,
    selector_addresses: HashSet<Address>,
    modal_groups: Vec<ModalGroupInfo>,
    initial_state: ModalState,
}

impl<C> Dialect<C> {
    /**
     * Start composing a dialect for a consumer-defined context type.
     */
    pub fn builder(name: impl Into<String>) -> DialectBuilder<C> {
        DialectBuilder::new(name)
    }

    /// Consume this dialect to compose a new one, retaining modal policies and initial selections.
    pub fn into_builder(self) -> DialectBuilder<C> {
        let mut builder = DialectBuilder::new(self.name);
        for registered in self.instructions {
            builder = builder.instruction_arc(registered.instruction);
        }
        for group in self.modal_groups {
            builder = builder
                .modal_group(ModalGroup::new(group.id().as_str()).implicit(group.implicit()));
            if let Some(selector) = group.initial() {
                builder = builder.initial_selector(selector.clone());
            }
        }
        builder
    }

    /// Iterate over the handlers selected by the initial modal state.
    pub fn initial_instructions(&self) -> impl Iterator<Item = &dyn Instruction<C>> {
        self.modal_groups
            .iter()
            .filter_map(|group| group.initial())
            .filter_map(|selector| self.instruction(selector))
    }

    /**
     * Borrow the dialect name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }

    /**
     * Borrow the modal state configured for a newly created interpreter.
     */
    pub fn initial_state(&self) -> &ModalState {
        &self.initial_state
    }

    /**
     * Iterate over registered handlers and their definitions in registration order.
     */
    pub fn instructions(
        &self,
    ) -> impl Iterator<Item = (&dyn Instruction<C>, &InstructionDefinition)> {
        self.instructions
            .iter()
            .map(|registered| (registered.instruction.as_ref(), &registered.definition))
    }

    /**
     * Borrow every registered instruction definition.
     */
    pub fn definitions(&self) -> impl Iterator<Item = &InstructionDefinition> {
        self.instructions
            .iter()
            .map(|registered| &registered.definition)
    }

    /**
     * Find a definition by its complete selector.
     */
    pub fn definition(&self, selector: &InstructionSelector) -> Option<&InstructionDefinition> {
        self.selectors
            .get(selector)
            .map(|&index| &self.instructions[index].definition)
    }

    /**
     * Find a registered handler by its complete selector.
     */
    pub fn instruction(&self, selector: &InstructionSelector) -> Option<&dyn Instruction<C>> {
        self.selectors
            .get(selector)
            .map(|&index| self.instructions[index].instruction.as_ref())
    }

    /**
     * Find a definition by exact instruction code such as `G01`.
     */
    pub fn definition_for_code(&self, code: impl AsRef<str>) -> Option<&InstructionDefinition> {
        let selector = InstructionSelector::exact(code).ok()?;
        self.definition(&selector)
    }

    /**
     * Borrow a modal group's merged policy.
     */
    pub fn modal_group(&self, id: &ModalGroupId) -> Option<&ModalGroupInfo> {
        self.modal_groups.iter().find(|group| group.id() == id)
    }

    /**
     * Borrow all declared modal groups in identifier order.
     */
    pub fn modal_groups(&self) -> &[ModalGroupInfo] {
        &self.modal_groups
    }

    /**
     * Report whether any registered selector uses this address.
     */
    pub fn has_selector_address(&self, address: &Address) -> bool {
        self.selector_addresses.contains(address)
    }

    /**
     * Borrow a registered handler by instruction index.
     */
    pub(crate) fn instruction_at(&self, index: usize) -> &dyn Instruction<C> {
        self.instructions[index].instruction.as_ref()
    }

    /**
     * Borrow a registered definition by instruction index.
     */
    fn definition_at(&self, index: usize) -> &InstructionDefinition {
        &self.instructions[index].definition
    }

    /**
     * Find a registered instruction by selector.
     */
    fn index_for_selector(&self, selector: &InstructionSelector) -> Option<usize> {
        self.selectors.get(selector).copied()
    }

    /**
     * Match a word against exact and address selectors.
     */
    fn match_word(&self, word: &Word) -> Option<MatchedSelector> {
        let exact_key = (
            word.address().clone(),
            InstructionCode::new(word.value().canonical()),
        );
        if let Ok(code) = exact_key.1
            && let Some(&index) = self.exact.get(&(exact_key.0, code))
        {
            return Some(MatchedSelector {
                index,
                address_selector: false,
            });
        }
        self.address
            .get(word.address())
            .map(|&index| MatchedSelector {
                index,
                address_selector: true,
            })
    }

    /**
     * Resolve one block against an existing modal state without mutating it.
     */
    pub fn resolve_block(
        &self,
        block: &Block,
        state: &ModalState,
    ) -> Result<ResolvedBlock, ResolveError> {
        resolve_block_impl(self, block, state)
    }
}

#[derive(Clone, Copy)]
struct MatchedSelector {
    index: usize,
    address_selector: bool,
}
