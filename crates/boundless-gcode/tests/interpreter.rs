use boundless_gcode::{
    Arguments, BlockErrorKind, Dialect, Instruction, InstructionDefinition, InstructionError,
    Interpreter, InvocationOrigin, Parameter, Parser, ResolveErrorKind,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum TestMode {
    #[default]
    Absolute,
    Incremental,
}

struct Noop {
    definition: InstructionDefinition,
}

impl Noop {
    /**
     * Wrap a definition in a non-executing test handler.
     */
    fn new(definition: InstructionDefinition) -> Self {
        Self { definition }
    }
}

impl<C> Instruction<C> for Noop {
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
 * Build the G01-like definition used by interpreter tests.
 */
fn g01_definition() -> InstructionDefinition {
    InstructionDefinition::builder("G01")
        .description("test linear")
        .modal_group("motion")
        .implicit_modal()
        .parameter(Parameter::decimal("X").optional())
        .parameter(Parameter::decimal("Y").optional())
        .parameter(Parameter::decimal("Z").optional())
        .parameter(Parameter::decimal("F").optional())
        .build()
        .unwrap()
}

/**
 * Build a distance-mode definition for the requested code.
 */
fn distance_definition(code: &str) -> InstructionDefinition {
    InstructionDefinition::builder(code)
        .modal_group("distance")
        .execution_priority(-10)
        .build()
        .unwrap()
}

/**
 * Build a dialect containing G01 and both distance modes.
 */
fn test_dialect() -> Dialect<()> {
    Dialect::builder("test")
        .instruction(Noop::new(g01_definition()))
        .instruction(Noop::new(distance_definition("G90")))
        .instruction(Noop::new(distance_definition("G91")))
        .initial_instruction("G90")
        .build()
        .unwrap()
}

/**
 * Parse a one-block test program and return its block.
 */
fn parse_single(source: &str) -> boundless_gcode::Block {
    Parser::new().parse(source).unwrap().blocks()[0].clone()
}

/**
 * Resolve a block against the dialect initial state.
 */
fn resolve(dialect: &Dialect<()>, source: &str) -> boundless_gcode::ResolvedBlock {
    let block = parse_single(source);
    dialect
        .resolve_block(&block, dialect.initial_state())
        .unwrap()
}

/**
 * Resolve a block expected to fail.
 */
fn resolve_error(dialect: &Dialect<()>, source: &str) -> boundless_gcode::ResolveError {
    let block = parse_single(source);
    dialect
        .resolve_block(&block, dialect.initial_state())
        .unwrap_err()
}

/**
 * Resolves whole block parameter ownership.
 */
#[test]
fn resolves_whole_block_parameter_ownership() {
    let dialect = Dialect::<()>::builder("ownership")
        .instruction(Noop::new(g01_definition()))
        .instruction(Noop::new(
            InstructionDefinition::builder("M36")
                .parameter(Parameter::integer("E").required())
                .build()
                .unwrap(),
        ))
        .build()
        .unwrap();
    let resolved = resolve(&dialect, "G01 X10 M36 E101 Y20");
    assert_eq!(resolved.instructions().len(), 2);
    assert_eq!(resolved.instructions()[0].selector().to_string(), "G1");
    assert_eq!(
        resolved.instructions()[0].arguments().decimal("X").unwrap(),
        10.0
    );
    assert_eq!(
        resolved.instructions()[0].arguments().decimal("Y").unwrap(),
        20.0
    );
    assert_eq!(
        resolved.instructions()[1].arguments().integer("E").unwrap(),
        101
    );
}

/**
 * Verifies address selectors expose inline integer argument.
 */
#[test]
fn address_selector_exposes_inline_integer_argument() {
    let dialect = Dialect::<()>::builder("address")
        .instruction(Noop::new(
            InstructionDefinition::address("SA")
                .inline_integer()
                .build()
                .unwrap(),
        ))
        .build()
        .unwrap();
    let resolved = resolve(&dialect, "SA12");
    assert_eq!(resolved.instructions().len(), 1);
    assert_eq!(
        resolved.instructions()[0]
            .arguments()
            .inline_integer()
            .unwrap(),
        12
    );
}

/**
 * Applies defaults and distinguishes origins.
 */
#[test]
fn applies_defaults_and_distinguishes_origins() {
    let dialect = Dialect::<()>::builder("defaults")
        .instruction(Noop::new(
            InstructionDefinition::builder("G74")
                .parameter(Parameter::decimal("H").required())
                .parameter(Parameter::decimal("R").default_decimal(5.0))
                .parameter(Parameter::decimal("F").optional())
                .build()
                .unwrap(),
        ))
        .build()
        .unwrap();
    let resolved = resolve(&dialect, "G74 H2");
    let arguments = resolved.instructions()[0].arguments();
    assert_eq!(arguments.decimal("H").unwrap(), 2.0);
    assert_eq!(arguments.decimal("R").unwrap(), 5.0);
    assert!(!arguments.is_provided(&boundless_gcode::Address::new("R").unwrap()));
    assert_eq!(arguments.optional_decimal("F").unwrap(), None);
}

/**
 * Rejects invalid integer and duplicate parameters.
 */
#[test]
fn rejects_invalid_integer_and_duplicate_parameters() {
    let dialect = Dialect::<()>::builder("integer")
        .instruction(Noop::new(
            InstructionDefinition::builder("M36")
                .parameter(Parameter::integer("E").required())
                .build()
                .unwrap(),
        ))
        .build()
        .unwrap();
    let error = resolve_error(&dialect, "M36 E1.5");
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::InvalidParameterType { .. }
    ));
    let error = resolve_error(&dialect, "M36 E999999999999999999999999");
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::InvalidParameterType { .. }
    ));

    let dialect = test_dialect();
    let error = resolve_error(&dialect, "G01 X10 X20");
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::DuplicateParameter { .. }
    ));
}

/**
 * Rejects missing required and out-of-range parameters.
 */
#[test]
fn rejects_missing_required_and_out_of_range_parameters() {
    let dialect = Dialect::<()>::builder("bounds")
        .instruction(Noop::new(
            InstructionDefinition::builder("G74")
                .parameter(
                    Parameter::decimal("H")
                        .required()
                        .min_decimal(0.0)
                        .max_decimal(10.0),
                )
                .build()
                .unwrap(),
        ))
        .build()
        .unwrap();
    let error = resolve_error(&dialect, "G74");
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::MissingRequiredParameter { .. }
    ));
    let error = resolve_error(&dialect, "G74 H20");
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::InvalidParameterValue { .. }
    ));
    let error = resolve_error(&dialect, "G74 H-1");
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::InvalidParameterValue { .. }
    ));
}

/**
 * Verifies arguments expose bound parameter groups.
 */
#[test]
fn arguments_expose_bound_parameter_groups() {
    let dialect = Dialect::<()>::builder("groups")
        .instruction(Noop::new(
            InstructionDefinition::builder("G01")
                .parameter_group(
                    "coordinates",
                    [
                        Parameter::decimal("X").optional(),
                        Parameter::decimal("Y").optional(),
                    ],
                )
                .build()
                .unwrap(),
        ))
        .build()
        .unwrap();
    let resolved = resolve(&dialect, "G01 X10 Y20");
    let group = resolved.instructions()[0]
        .arguments()
        .group("coordinates")
        .unwrap();
    assert_eq!(group.len(), 2);
    assert_eq!(group.iter().next().unwrap().address().as_str(), "X");
    assert_eq!(
        group.iter().next().unwrap().value(),
        boundless_gcode::ParameterValue::Decimal(10.0)
    );
}

/**
 * Verifies independent implicit modal groups can share one block.
 */
#[test]
fn independent_implicit_modal_groups_can_share_one_block() {
    let dialect = Dialect::<()>::builder("modal-groups")
        .instruction(Noop::new(g01_definition()))
        .instruction(Noop::new(
            InstructionDefinition::builder("M03")
                .modal_group("spindle")
                .implicit_modal()
                .parameter(Parameter::decimal("S").optional())
                .build()
                .unwrap(),
        ))
        .initial_instruction("G01")
        .build()
        .unwrap();
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = ();
    interpreter
        .execute_block(&parse_single("M03 S500"), &mut context)
        .unwrap();
    let resolved = dialect
        .resolve_block(&parse_single("X20 S700"), interpreter.modal_state())
        .unwrap();
    assert_eq!(resolved.instructions().len(), 2);
    assert_eq!(resolved.instructions()[0].selector().to_string(), "G1");
    assert_eq!(
        resolved.instructions()[0].arguments().decimal("X").unwrap(),
        20.0
    );
    assert_eq!(resolved.instructions()[1].selector().to_string(), "M3");
    assert_eq!(
        resolved.instructions()[1].arguments().decimal("S").unwrap(),
        700.0
    );
}

/**
 * Rejects unknown and ambiguous words.
 */
#[test]
fn rejects_unknown_and_ambiguous_words() {
    let dialect = test_dialect();
    let error = resolve_error(&dialect, "G01 X10 Q5");
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::UnknownParameter { .. }
    ));
    let error = resolve_error(&dialect, "G00 X10");
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::UnknownInstruction { .. }
    ));

    let dialect = Dialect::<()>::builder("ambiguous")
        .instruction(Noop::new(
            InstructionDefinition::builder("G01")
                .parameter(Parameter::decimal("X").optional())
                .build()
                .unwrap(),
        ))
        .instruction(Noop::new(
            InstructionDefinition::builder("G74")
                .parameter(Parameter::decimal("X").optional())
                .build()
                .unwrap(),
        ))
        .build()
        .unwrap();
    let error = resolve_error(&dialect, "G01 X10 G74 X20");
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::AmbiguousParameter { .. }
    ));
}

/**
 * Rejects modal conflicts and orders mode changes first.
 */
#[test]
fn rejects_modal_conflicts_and_orders_mode_changes_first() {
    let dialect = test_dialect();
    let error = resolve_error(&dialect, "G90 G91");
    assert!(matches!(
        error.kind(),
        ResolveErrorKind::ModalConflict { .. }
    ));

    let resolved = resolve(&dialect, "G01 X10 G91");
    assert_eq!(resolved.instructions().len(), 2);
    assert_eq!(resolved.instructions()[0].selector().to_string(), "G91");
    assert_eq!(resolved.instructions()[1].selector().to_string(), "G1");
    assert!(matches!(
        resolved.instructions()[0].origin(),
        InvocationOrigin::Explicit { word_index: 2 }
    ));
}

/**
 * Verifies implicit modal continuation uses active motion instruction.
 */
#[test]
fn implicit_modal_continuation_uses_active_motion_instruction() {
    let dialect = test_dialect();
    let mut interpreter = Interpreter::new(&dialect);
    let program = Parser::new().parse("G90\nG01 X10 Y20\nX30\nY50").unwrap();
    let mut context = ();
    interpreter.execute(&program, &mut context).unwrap();

    let state = interpreter.modal_state();
    assert_eq!(state.active_by_name("motion").unwrap().to_string(), "G1");
    assert_eq!(state.active_by_name("distance").unwrap().to_string(), "G90");

    let resolved = dialect
        .resolve_block(&parse_single("X30"), interpreter.modal_state())
        .unwrap();
    assert_eq!(resolved.instructions().len(), 1);
    assert!(matches!(
        resolved.instructions()[0].origin(),
        InvocationOrigin::Implicit { word_index: 0 }
    ));
    assert_eq!(
        resolved.instructions()[0].arguments().decimal("X").unwrap(),
        30.0
    );
}

/**
 * Verifies modal instruction without parameters does not move.
 */
#[test]
fn modal_instruction_without_parameters_does_not_move() {
    let dialect = test_dialect();
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = ();
    let block = parse_single("G01");
    let report = interpreter.execute_block(&block, &mut context).unwrap();
    assert_eq!(report.instructions_executed(), 1);
    assert_eq!(
        interpreter
            .modal_state()
            .active_by_name("motion")
            .unwrap()
            .to_string(),
        "G1"
    );
    let resolved = dialect
        .resolve_block(&parse_single("G90"), interpreter.modal_state())
        .unwrap();
    assert_eq!(resolved.instructions().len(), 1);
    assert_eq!(resolved.instructions()[0].selector().to_string(), "G90");
}

/**
 * Verifies F-only block invokes active motion instruction.
 */
#[test]
fn f_only_block_invokes_active_motion_instruction() {
    let dialect = test_dialect();
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = ();
    interpreter
        .execute_block(&parse_single("G01"), &mut context)
        .unwrap();
    let resolved = dialect
        .resolve_block(&parse_single("F100"), interpreter.modal_state())
        .unwrap();
    assert_eq!(resolved.instructions().len(), 1);
    assert_eq!(resolved.instructions()[0].selector().to_string(), "G1");
    assert_eq!(
        resolved.instructions()[0].arguments().decimal("F").unwrap(),
        100.0
    );
}

/**
 * Verifies independent sessions do not share modal state.
 */
#[test]
fn independent_sessions_do_not_share_modal_state() {
    let dialect = test_dialect();
    let mut first = Interpreter::new(&dialect);
    let second = Interpreter::new(&dialect);
    let mut context = ();
    first
        .execute_block(&parse_single("G91"), &mut context)
        .unwrap();
    assert_eq!(
        first
            .modal_state()
            .active_by_name("distance")
            .unwrap()
            .to_string(),
        "G91"
    );
    assert_eq!(
        second
            .modal_state()
            .active_by_name("distance")
            .unwrap()
            .to_string(),
        "G90"
    );
}

#[derive(Default)]
struct MockContext {
    distance: TestMode,
    position: [f64; 3],
    feed: Option<f64>,
    targets: Vec<[f64; 3]>,
    log: Vec<String>,
}

impl MockContext {
    /**
     * Create an empty absolute-mode mock machine.
     */
    fn new() -> Self {
        Self {
            distance: TestMode::Absolute,
            ..Self::default()
        }
    }
}

struct MockDistance {
    definition: InstructionDefinition,
    absolute: bool,
}

impl Instruction<MockContext> for MockDistance {
    /**
     * Borrow the declarative instruction metadata.
     */
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    /**
     * Execute the instruction against the supplied context.
     */
    fn execute(
        &self,
        _arguments: &Arguments,
        context: &mut MockContext,
    ) -> Result<(), InstructionError> {
        context.distance = if self.absolute {
            TestMode::Absolute
        } else {
            TestMode::Incremental
        };
        context.log.push(self.definition.selector().to_string());
        Ok(())
    }
}

struct MockLinear {
    definition: InstructionDefinition,
}

impl Instruction<MockContext> for MockLinear {
    /**
     * Borrow the declarative instruction metadata.
     */
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    /**
     * Execute the instruction against the supplied context.
     */
    fn execute(
        &self,
        arguments: &Arguments,
        context: &mut MockContext,
    ) -> Result<(), InstructionError> {
        if let Some(feed) = arguments.optional_decimal("F").unwrap() {
            context.feed = Some(feed);
        }
        let x = arguments.optional_decimal("X").unwrap();
        let y = arguments.optional_decimal("Y").unwrap();
        if x.is_none() && y.is_none() {
            context.log.push("G01 idle".into());
            return Ok(());
        }
        if context.feed.is_none() {
            return Err(InstructionError::new("test.missing_feed", "feed required"));
        }
        let mut next = context.position;
        if let Some(x) = x {
            next[0] = match context.distance {
                TestMode::Absolute => x,
                TestMode::Incremental => next[0] + x,
            };
        }
        if let Some(y) = y {
            next[1] = match context.distance {
                TestMode::Absolute => y,
                TestMode::Incremental => next[1] + y,
            };
        }
        context.position = next;
        context.targets.push(next);
        context.log.push("G01 move".into());
        Ok(())
    }
}

/**
 * Build the executable mock dialect.
 */
fn execution_dialect() -> Dialect<MockContext> {
    Dialect::builder("execute")
        .instruction(MockLinear {
            definition: g01_definition(),
        })
        .instruction(MockDistance {
            definition: distance_definition("G90"),
            absolute: true,
        })
        .instruction(MockDistance {
            definition: distance_definition("G91"),
            absolute: false,
        })
        .initial_instruction("G90")
        .build()
        .unwrap()
}

/**
 * Executes modal programs in planned order.
 */
#[test]
fn executes_modal_programs_in_planned_order() {
    let dialect = execution_dialect();
    let program = Parser::new()
        .parse("G90\nG01 X10 Y20 F100\nX30\nG91\nG01 X5 Y-10\nG90\nG01 Y0")
        .unwrap();
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = MockContext::new();
    let report = interpreter.execute(&program, &mut context).unwrap();
    assert_eq!(report.blocks_executed(), 7);
    assert_eq!(
        context.targets,
        [
            [10.0, 20.0, 0.0],
            [30.0, 20.0, 0.0],
            [35.0, 10.0, 0.0],
            [35.0, 0.0, 0.0]
        ]
    );
}

/**
 * Verifies distance change runs before textually earlier motion.
 */
#[test]
fn distance_change_runs_before_textually_earlier_motion() {
    let dialect = execution_dialect();
    let program = Parser::new().parse("G01 X10 G91 F100").unwrap();
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = MockContext::new();
    interpreter.execute(&program, &mut context).unwrap();
    assert_eq!(context.position[0], 10.0);
    assert_eq!(context.distance, TestMode::Incremental);
    assert_eq!(context.log[0], "G91");
    assert_eq!(context.log[1], "G01 move");
}

/**
 * Verifies failed instruction does not commit modal state.
 */
#[test]
fn failed_instruction_does_not_commit_modal_state() {
    let dialect = execution_dialect();
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = MockContext::new();
    interpreter
        .execute_block(&parse_single("G01"), &mut context)
        .unwrap();
    let failing = Parser::new().parse("G01 X5").unwrap();
    let error = interpreter.execute(&failing, &mut context).unwrap_err();
    match error {
        boundless_gcode::InterpreterError::Block { block_index, error } => {
            assert_eq!(block_index, 0);
            assert!(matches!(error.kind(), BlockErrorKind::Instruction { .. }));
        }
    }
    assert_eq!(
        interpreter
            .modal_state()
            .active_by_name("motion")
            .unwrap()
            .to_string(),
        "G1"
    );
    assert_eq!(context.targets.len(), 0);
}

/**
 * Verifies resolution failure executes no handlers.
 */
#[test]
fn resolution_failure_executes_no_handlers() {
    let dialect = execution_dialect();
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = MockContext::new();
    let program = Parser::new().parse("G90 G01 X10 G91").unwrap();
    let error = interpreter.execute(&program, &mut context).unwrap_err();
    assert!(matches!(
        error,
        boundless_gcode::InterpreterError::Block { .. }
    ));
    assert!(context.log.is_empty());
    assert_eq!(context.targets.len(), 0);
}

/**
 * Verifies a custom handler can reuse a definition.
 */
#[test]
fn custom_handler_can_reuse_a_definition() {
    let definition = InstructionDefinition::builder("G74")
        .modal_group("motion")
        .implicit_modal()
        .parameter(Parameter::decimal("X").optional())
        .build()
        .unwrap();
    let shared = definition.clone();
    let dialect = Dialect::<MockContext>::builder("reuse")
        .instruction(MockLinear { definition })
        .build()
        .unwrap();
    assert_eq!(dialect.definition_for_code("G74").unwrap(), &shared);
}
