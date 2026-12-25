use std::collections::{HashMap, HashSet};

use super::Dialect;
use super::binding::{Binding, claim_parameter, inline_error};
use super::error::{ResolveError, ResolveErrorKind};
use super::modal::ModalState;
use super::resolved::{InvocationOrigin, ResolvedBlock, ResolvedInstruction};
use crate::arguments::BoundArgument;
use crate::{ArgumentOrigin, Arguments, Block, InstructionSelector, ModalGroupId, Word};

/**
 * Resolve one block against modal state without side effects.
 */
pub(super) fn resolve_block<C>(
    dialect: &Dialect<C>,
    block: &Block,
    state: &ModalState,
) -> Result<ResolvedBlock, ResolveError> {
    let words = block.words();
    let mut claimed = vec![false; words.len()];
    let mut bindings: Vec<Binding> = Vec::new();
    let mut selected = HashSet::new();
    let mut selected_groups: HashMap<ModalGroupId, InstructionSelector> = HashMap::new();

    for (word_index, word) in words.iter().enumerate() {
        let Some(matched) = dialect.match_word(word) else {
            continue;
        };
        if !selected.insert(matched.index) {
            return Err(ResolveError::at_word(
                ResolveErrorKind::DuplicateInstruction {
                    selector: dialect.definition_at(matched.index).selector().clone(),
                },
                word.span(),
                word_index,
                Some(dialect.definition_at(matched.index).selector()),
            ));
        }
        let definition = dialect.definition_at(matched.index);
        if let Some(group) = definition.modal_group() {
            if let Some(first) = selected_groups.get(group) {
                return Err(ResolveError::at_word(
                    ResolveErrorKind::ModalConflict {
                        group: group.clone(),
                        first: first.clone(),
                        second: definition.selector().clone(),
                    },
                    word.span(),
                    word_index,
                    Some(definition.selector()),
                ));
            }
            selected_groups.insert(group.clone(), definition.selector().clone());
        }
        let mut binding = Binding::new(
            matched.index,
            Some(word_index),
            definition.parameters().len(),
        );
        if matched.address_selector {
            let kind = definition
                .inline_kind()
                .expect("address selectors always declare an inline kind");
            let value = kind.parse_literal(word.value()).map_err(|error| {
                ResolveError::at_word(
                    inline_error(definition, error),
                    word.span(),
                    word_index,
                    Some(definition.selector()),
                )
            })?;
            kind.validate(value).map_err(|error| {
                ResolveError::at_word(
                    ResolveErrorKind::InvalidInlineArgument {
                        instruction: definition.selector().to_string(),
                        message: error.to_string(),
                    },
                    word.span(),
                    word_index,
                    Some(definition.selector()),
                )
            })?;
            binding.inline = Some(value);
        }
        claimed[word_index] = true;
        bindings.push(binding);
    }

    for (word_index, word) in words.iter().enumerate() {
        if claimed[word_index] {
            continue;
        }
        let mut matches = Vec::new();
        for (binding_index, binding) in bindings.iter().enumerate() {
            let definition = dialect.definition_at(binding.index);
            if let Some(parameter_index) = definition
                .parameters()
                .iter()
                .position(|parameter| parameter.address() == word.address())
            {
                matches.push((binding_index, parameter_index));
            }
        }
        if matches.len() > 1 {
            let candidates = matches
                .iter()
                .map(|(binding_index, _)| {
                    dialect
                        .definition_at(bindings[*binding_index].index)
                        .selector()
                        .to_string()
                })
                .collect();
            return Err(ResolveError::at_word(
                ResolveErrorKind::AmbiguousParameter {
                    address: word.address().clone(),
                    candidates,
                },
                word.span(),
                word_index,
                None,
            ));
        }
        if let Some((binding_index, parameter_index)) = matches.pop() {
            claim_parameter(
                dialect,
                &mut bindings[binding_index],
                parameter_index,
                word_index,
                word,
            )?;
            claimed[word_index] = true;
        }
    }

    let explicit_groups: HashSet<ModalGroupId> = bindings
        .iter()
        .filter_map(|binding| dialect.definition_at(binding.index).modal_group().cloned())
        .collect();
    let mut implicit_bindings: HashMap<usize, usize> = HashMap::new();
    for (word_index, word) in words.iter().enumerate() {
        if claimed[word_index] {
            continue;
        }
        let mut candidates: Vec<(usize, usize)> = Vec::new();
        for group in &dialect.modal_groups {
            if !group.implicit || explicit_groups.contains(group.id()) {
                continue;
            }
            let Some(selector) = state.active(group.id()) else {
                continue;
            };
            let Some(index) = dialect.index_for_selector(selector) else {
                continue;
            };
            if selected.contains(&index) {
                continue;
            }
            let definition = dialect.definition_at(index);
            if let Some(parameter_index) = definition
                .parameters()
                .iter()
                .position(|parameter| parameter.address() == word.address())
            {
                candidates.push((index, parameter_index));
            }
        }
        if candidates.len() > 1 {
            return Err(ResolveError::at_word(
                ResolveErrorKind::AmbiguousParameter {
                    address: word.address().clone(),
                    candidates: candidates
                        .iter()
                        .map(|(index, _)| dialect.definition_at(*index).selector().to_string())
                        .collect(),
                },
                word.span(),
                word_index,
                None,
            ));
        }
        let Some((instruction_index, parameter_index)) = candidates.pop() else {
            continue;
        };
        let binding_index = if let Some(&binding_index) = implicit_bindings.get(&instruction_index)
        {
            binding_index
        } else {
            let definition = dialect.definition_at(instruction_index);
            bindings.push(Binding::new(
                instruction_index,
                None,
                definition.parameters().len(),
            ));
            let binding_index = bindings.len() - 1;
            implicit_bindings.insert(instruction_index, binding_index);
            binding_index
        };
        if bindings[binding_index].first_parameter_word.is_none() {
            bindings[binding_index].first_parameter_word = Some(word_index);
        }
        claim_parameter(
            dialect,
            &mut bindings[binding_index],
            parameter_index,
            word_index,
            word,
        )?;
        claimed[word_index] = true;
    }

    for (word_index, word) in words.iter().enumerate() {
        if claimed[word_index] {
            continue;
        }
        let kind = if dialect.has_selector_address(word.address())
            || (bindings.is_empty() && word_index == 0)
        {
            ResolveErrorKind::UnknownInstruction {
                word: format!("{}{}", word.address(), word.value().raw()),
            }
        } else {
            ResolveErrorKind::UnknownParameter {
                address: word.address().clone(),
            }
        };
        return Err(ResolveError::at_word(kind, word.span(), word_index, None));
    }

    let mut resolved = Vec::with_capacity(bindings.len());
    for binding in &bindings {
        let definition = dialect.definition_at(binding.index);
        let mut values = Vec::new();
        for (parameter_index, parameter) in definition.parameters().iter().enumerate() {
            if let Some((_, value)) = binding.parameters[parameter_index] {
                values.push(BoundArgument {
                    address: parameter.address().clone(),
                    value,
                    origin: ArgumentOrigin::Explicit,
                });
            } else if let Some(default) = parameter.default_value() {
                values.push(BoundArgument {
                    address: parameter.address().clone(),
                    value: default,
                    origin: ArgumentOrigin::Default,
                });
            } else if parameter.is_required() {
                let span = binding
                    .selection_word
                    .and_then(|index| words.get(index))
                    .map_or(block.span(), Word::span);
                return Err(ResolveError::at_word(
                    ResolveErrorKind::MissingRequiredParameter {
                        address: parameter.address().clone(),
                        instruction: definition.selector().to_string(),
                    },
                    span,
                    block
                        .words()
                        .iter()
                        .position(|word| word.span() == span)
                        .unwrap_or(binding.order_source()),
                    Some(definition.selector()),
                ));
            }
        }
        let origin = if let Some(word_index) = binding.selection_word {
            InvocationOrigin::Explicit { word_index }
        } else {
            InvocationOrigin::Implicit {
                word_index: binding.first_parameter_word.unwrap_or(0),
            }
        };
        let arguments = Arguments::new(
            values,
            binding.inline,
            definition.parameter_groups().to_vec(),
        );
        dialect
            .instruction_at(binding.index)
            .validate(&arguments, block)
            .map_err(|(code, span)| {
                ResolveError::at_word(
                    ResolveErrorKind::InstructionValidation { code },
                    span,
                    block
                        .words()
                        .iter()
                        .position(|word| word.span() == span)
                        .unwrap_or(binding.order_source()),
                    Some(definition.selector()),
                )
            })?;
        resolved.push(ResolvedInstruction::new(
            definition.selector().clone(),
            arguments,
            origin,
            binding.index,
            definition.execution_priority(),
            binding.order_source(),
        ));
    }
    resolved.sort_by_key(|instruction| {
        (
            instruction.order_priority,
            instruction.order_source,
            instruction.instruction_index,
        )
    });

    let mut resulting_state = state.clone();
    for binding in &bindings {
        let definition = dialect.definition_at(binding.index);
        if let Some(group) = definition.modal_group() {
            resulting_state.set(group.clone(), definition.selector().clone());
        }
    }
    Ok(ResolvedBlock::new(block.span(), resolved, resulting_state))
}
