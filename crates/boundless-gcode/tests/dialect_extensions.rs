use boundless_gcode::{
    Arguments, Block, Dialect, Instruction, InstructionDefinition, InstructionError, Interpreter,
    Parser, SchemaError, SourceSpan,
};

struct Handler {
    definition: InstructionDefinition,
    value: u32,
}

impl Handler {
    fn new(selector: &str, value: u32) -> Self {
        Self {
            definition: InstructionDefinition::builder(selector)
                .modal_group("mode")
                .build()
                .unwrap(),
            value,
        }
    }
}

impl Instruction<Vec<u32>> for Handler {
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    fn validate(&self, _: &Arguments, block: &Block) -> Result<(), (&'static str, SourceSpan)> {
        if self.value == 0 {
            Err(("custom.rejected", block.span()))
        } else {
            Ok(())
        }
    }

    fn initialize(&self, context: &mut Vec<u32>) {
        context.push(self.value);
    }

    fn execute(&self, _: &Arguments, context: &mut Vec<u32>) -> Result<(), InstructionError> {
        context.push(self.value);
        Ok(())
    }
}

#[test]
fn replacement_preserves_initial_selection_and_policy() {
    let dialect = Dialect::builder("base")
        .instruction(Handler::new("G90", 1))
        .initial_instruction("G90")
        .build()
        .unwrap()
        .into_builder()
        .replace(Handler::new("G90", 2))
        .build()
        .unwrap();
    assert!(!dialect.modal_groups()[0].implicit());
    let mut context = Vec::new();
    dialect
        .initial_instructions()
        .next()
        .unwrap()
        .initialize(&mut context);
    let program = Parser::new().parse("G90").unwrap();
    Interpreter::new(&dialect)
        .execute(&program, &mut context)
        .unwrap();
    assert_eq!(context, [2, 2]);
}

#[test]
fn invalid_replacements_and_duplicates_are_rejected() {
    let result = Dialect::builder("base")
        .instruction(Handler::new("G90", 1))
        .replace(Handler::new("G91", 2))
        .build();
    assert!(matches!(result, Err(SchemaError::UnknownReplacement(_))));
    let result = Dialect::builder("base")
        .instruction(Handler::new("G90", 1))
        .instruction(Handler::new("G90", 2))
        .build();
    assert!(matches!(result, Err(SchemaError::DuplicateSelector(_))));
}

#[test]
fn validation_rejects_before_execution() {
    let dialect = Dialect::builder("base")
        .instruction(Handler::new("G90", 0))
        .build()
        .unwrap();
    let mut context = Vec::new();
    let program = Parser::new().parse("G90").unwrap();
    assert!(
        Interpreter::new(&dialect)
            .execute(&program, &mut context)
            .is_err()
    );
    assert!(context.is_empty());
}
