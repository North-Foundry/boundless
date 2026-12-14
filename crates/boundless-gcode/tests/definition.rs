use boundless_gcode::{
    Address, Arguments, Dialect, Instruction, InstructionDefinition, InstructionError,
    InstructionSelector, Parameter, ParameterGroupId, ParameterKind, ParameterValue, SchemaError,
};

struct TestInstruction {
    definition: InstructionDefinition,
}

impl TestInstruction {
    /**
     * Wrap a definition in a non-executing test handler.
     */
    fn new(definition: InstructionDefinition) -> Self {
        Self { definition }
    }
}

impl<C> Instruction<C> for TestInstruction {
    /**
     * Borrow the declarative instruction metadata.
     */
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    /**
     * Execute the instruction against the supplied context.
     */
    fn execute(&self, _arguments: &Arguments, _context: &mut C) -> Result<(), InstructionError> {
        Ok(())
    }
}

/**
 * Borrow the declarative instruction metadata.
 */
fn definition(selector: &str) -> InstructionDefinition {
    InstructionDefinition::builder(selector).build().unwrap()
}

/**
 * Verifies exact selectors normalize leading and trailing zeros.
 */
#[test]
fn exact_selectors_normalize_leading_and_trailing_zeros() {
    let g1 = InstructionSelector::exact("G01").unwrap();
    assert_eq!(g1, InstructionSelector::exact("G1").unwrap());
    assert_eq!(g1, InstructionSelector::exact("G01.0").unwrap());
    assert_ne!(
        InstructionSelector::exact("G38.2").unwrap(),
        InstructionSelector::exact("G38.3").unwrap()
    );
    assert_eq!(g1.to_string(), "G1");
}

/**
 * Verifies address selectors are distinct from exact codes.
 */
#[test]
fn address_selectors_are_distinct_from_exact_codes() {
    let selector = InstructionSelector::address("SA").unwrap();
    assert!(selector.is_address());
    assert_eq!(selector.code(), None);
    assert_eq!(selector.address_name().as_str(), "SA");
}

/**
 * Verifies dynamic parameter groups preserve declaration order.
 */
#[test]
fn dynamic_parameter_groups_preserve_declaration_order() {
    let parameters = ["X", "Y", "Z", "C"]
        .into_iter()
        .map(|address| Parameter::decimal(address).optional());
    let definition = InstructionDefinition::builder("G01")
        .parameter_group("coordinates", parameters)
        .parameter(Parameter::decimal("F").optional())
        .build()
        .unwrap();
    assert_eq!(definition.parameters().len(), 5);
    assert_eq!(definition.parameters()[0].address().as_str(), "X");
    assert_eq!(definition.parameters()[3].address().as_str(), "C");
    let group = definition
        .parameter_group(&ParameterGroupId::new("coordinates").unwrap())
        .unwrap();
    assert_eq!(group.addresses().len(), 4);
    assert_eq!(group.addresses()[2].as_str(), "Z");
}

/**
 * Verifies required, optional, and default parameters validate.
 */
#[test]
fn required_optional_and_default_parameters_validate() {
    let definition = InstructionDefinition::builder("G74")
        .parameter(Parameter::decimal("H").required())
        .parameter(Parameter::decimal("R").optional())
        .parameter(Parameter::decimal("F").default_decimal(25.0))
        .build()
        .unwrap();
    assert!(definition.parameters()[0].is_required());
    assert!(!definition.parameters()[1].is_required());
    assert_eq!(definition.parameters()[1].default_value(), None);
    assert_eq!(
        definition.parameters()[2].default_value(),
        Some(ParameterValue::Decimal(25.0))
    );
}

/**
 * Rejects duplicate parameter addresses.
 */
#[test]
fn rejects_duplicate_parameter_addresses() {
    let error = InstructionDefinition::builder("G01")
        .parameter(Parameter::decimal("X"))
        .parameter(Parameter::decimal("x"))
        .build()
        .unwrap_err();
    assert!(matches!(error, SchemaError::DuplicateParameter { .. }));
}

/**
 * Rejects invalid parameter definitions.
 */
#[test]
fn rejects_invalid_parameter_definitions() {
    let error = InstructionDefinition::builder("G01")
        .parameter(Parameter::decimal("G"))
        .build()
        .unwrap_err();
    assert!(matches!(
        error,
        SchemaError::ParameterConflictsWithSelector { .. }
    ));

    let error = InstructionDefinition::builder("G01")
        .parameter(Parameter::decimal("X").default_decimal(1.0).required())
        .build()
        .unwrap_err();
    assert!(matches!(
        error,
        SchemaError::RequiredParameterWithDefault { .. }
    ));

    let error = InstructionDefinition::builder("M36")
        .parameter(Parameter::integer("E").default_decimal(1.0))
        .build()
        .unwrap_err();
    assert!(matches!(error, SchemaError::InvalidDefault { .. }));

    let error = InstructionDefinition::builder("G74")
        .parameter(Parameter::decimal("X").min_decimal(2.0).max_decimal(1.0))
        .build()
        .unwrap_err();
    assert!(
        matches!(error, SchemaError::InvalidRange { .. }),
        "unexpected error: {error:?}"
    );

    let error = InstructionDefinition::builder("G75")
        .parameter(Parameter::decimal("1"))
        .build()
        .unwrap_err();
    assert!(matches!(error, SchemaError::InvalidAddress { .. }));
}

/**
 * Rejects misconfigured selector and modal declarations.
 */
#[test]
fn rejects_misconfigured_selector_and_modal_declarations() {
    let error = InstructionDefinition::builder("G01")
        .inline_integer()
        .build()
        .unwrap_err();
    assert_eq!(error, SchemaError::InlineArgumentOnExactSelector);

    let error = InstructionDefinition::builder("G01")
        .implicit_modal()
        .build()
        .unwrap_err();
    assert_eq!(error, SchemaError::ImplicitModalWithoutGroup);

    let error = InstructionDefinition::builder("G01")
        .parameter_group("coordinates", [])
        .build()
        .unwrap_err();
    assert!(matches!(error, SchemaError::EmptyParameterGroup(_)));

    let error = InstructionDefinition::builder("M36")
        .parameter(Parameter::integer("E").min_decimal(1.0))
        .build()
        .unwrap_err();
    assert!(matches!(error, SchemaError::InvalidParameterDefinition(_)));

    let error = InstructionDefinition::builder("G74")
        .parameter(Parameter::decimal("H").min_integer(1))
        .build()
        .unwrap_err();
    assert!(matches!(error, SchemaError::InvalidParameterDefinition(_)));
}

/**
 * Verifies address selector defaults to decimal and supports integer arguments.
 */
#[test]
fn address_selector_defaults_to_decimal_and_supports_integer_arguments() {
    let decimal = InstructionDefinition::address("SA").build().unwrap();
    assert_eq!(decimal.inline_kind(), Some(ParameterKind::decimal()));
    let integer = InstructionDefinition::address("OT")
        .inline_integer()
        .build()
        .unwrap();
    assert_eq!(integer.inline_kind(), Some(ParameterKind::integer()));
}

/**
 * Verifies dialect rejects duplicate and ambiguous selectors.
 */
#[test]
fn dialect_rejects_duplicate_and_ambiguous_selectors() {
    let error = Dialect::<()>::builder("duplicate")
        .instruction(TestInstruction::new(definition("G01")))
        .instruction(TestInstruction::new(definition("G1")))
        .build()
        .err()
        .unwrap();
    assert!(matches!(error, SchemaError::DuplicateSelector(_)));

    let error = Dialect::<()>::builder("ambiguous")
        .instruction(TestInstruction::new(definition("G1")))
        .instruction(TestInstruction::new(
            InstructionDefinition::address("G").build().unwrap(),
        ))
        .build()
        .err()
        .unwrap();
    assert!(matches!(error, SchemaError::AmbiguousSelector(_)));
}

/**
 * Verifies dialect validates modal policy and initial instructions.
 */
#[test]
fn dialect_validates_modal_policy_and_initial_instructions() {
    let implicit = InstructionDefinition::builder("G01")
        .modal_group("motion")
        .implicit_modal()
        .build()
        .unwrap();
    let state_only = InstructionDefinition::builder("G02")
        .modal_group("motion")
        .build()
        .unwrap();
    let error = Dialect::<()>::builder("conflict")
        .instruction(TestInstruction::new(implicit))
        .instruction(TestInstruction::new(state_only))
        .build()
        .err()
        .unwrap();
    assert!(matches!(error, SchemaError::ModalGroupPolicyConflict(_)));

    let distance = InstructionDefinition::builder("G90")
        .modal_group("distance")
        .build()
        .unwrap();
    let error = Dialect::<()>::builder("missing")
        .instruction(TestInstruction::new(distance.clone()))
        .initial_instruction("G91")
        .build()
        .err()
        .unwrap();
    assert!(matches!(error, SchemaError::UnknownInitialInstruction(_)));

    let plain = definition("G01");
    let error = Dialect::<()>::builder("not-modal")
        .instruction(TestInstruction::new(plain))
        .initial_instruction("G01")
        .build()
        .err()
        .unwrap();
    assert!(matches!(
        error,
        SchemaError::InitialInstructionWithoutGroup(_)
    ));

    let dialect = Dialect::<()>::builder("valid")
        .instruction(TestInstruction::new(distance))
        .initial_instruction("G90")
        .build()
        .unwrap();
    assert_eq!(
        dialect
            .initial_state()
            .active_by_name("distance")
            .unwrap()
            .to_string(),
        "G90"
    );
}

/**
 * Verifies a definition can be reused with another handler.
 */
#[test]
fn definition_can_be_reused_with_another_handler() {
    let definition = InstructionDefinition::builder("G01")
        .parameter(Parameter::decimal("X").optional())
        .build()
        .unwrap();
    let first = TestInstruction::new(definition.clone());
    let second = TestInstruction::new(definition.clone());
    assert_eq!(first.definition, second.definition);
    let address = Address::new("X").unwrap();
    assert_eq!(
        first
            .definition
            .parameter(&address)
            .unwrap()
            .address()
            .as_str(),
        "X"
    );
}
