use super::Dialect;
use super::error::{ResolveError, ResolveErrorKind};
use crate::{InstructionDefinition, ParameterValue, ValueError, Word};

pub(super) struct Binding {
    pub(super) index: usize,
    pub(super) selection_word: Option<usize>,
    pub(super) first_parameter_word: Option<usize>,
    pub(super) parameters: Vec<Option<(usize, ParameterValue)>>,
    pub(super) inline: Option<ParameterValue>,
}

impl Binding {
    /**
     * Create an empty argument binding for an instruction.
     */
    pub(super) fn new(index: usize, selection_word: Option<usize>, parameter_count: usize) -> Self {
        Self {
            index,
            selection_word,
            first_parameter_word: None,
            parameters: vec![None; parameter_count],
            inline: None,
        }
    }

    /**
     * Return the first source word used for ordering.
     */
    pub(super) fn order_source(&self) -> usize {
        self.selection_word
            .or(self.first_parameter_word)
            .unwrap_or(usize::MAX)
    }
}

/**
 * Validate and attach one parameter word.
 */
pub(super) fn claim_parameter<C>(
    dialect: &Dialect<C>,
    binding: &mut Binding,
    parameter_index: usize,
    word_index: usize,
    word: &Word,
) -> Result<(), ResolveError> {
    let definition = dialect.definition_at(binding.index);
    let parameter = &definition.parameters()[parameter_index];
    if binding.parameters[parameter_index].is_some() {
        return Err(ResolveError::at_word(
            ResolveErrorKind::DuplicateParameter {
                address: parameter.address().clone(),
                instruction: definition.selector().to_string(),
            },
            word.span(),
            word_index,
            Some(definition.selector()),
        ));
    }
    let value = parameter
        .kind()
        .parse_literal(word.value())
        .map_err(|error| {
            let kind = match error {
                ValueError::Number(error) => ResolveErrorKind::InvalidParameterType {
                    address: parameter.address().clone(),
                    instruction: definition.selector().to_string(),
                    message: error.to_string(),
                },
                error => ResolveErrorKind::InvalidParameterValue {
                    address: parameter.address().clone(),
                    instruction: definition.selector().to_string(),
                    message: error.to_string(),
                },
            };
            ResolveError::at_word(kind, word.span(), word_index, Some(definition.selector()))
        })?;
    parameter.kind().validate(value).map_err(|error| {
        ResolveError::at_word(
            ResolveErrorKind::InvalidParameterValue {
                address: parameter.address().clone(),
                instruction: definition.selector().to_string(),
                message: error.to_string(),
            },
            word.span(),
            word_index,
            Some(definition.selector()),
        )
    })?;
    binding.parameters[parameter_index] = Some((word_index, value));
    if binding.first_parameter_word.is_none() {
        binding.first_parameter_word = Some(word_index);
    }
    Ok(())
}

/**
 * Build an invalid-inline-argument error.
 */
pub(super) fn inline_error(
    definition: &InstructionDefinition,
    error: ValueError,
) -> ResolveErrorKind {
    ResolveErrorKind::InvalidInlineArgument {
        instruction: definition.selector().to_string(),
        message: error.to_string(),
    }
}
