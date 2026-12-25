use std::time::Duration;

use boundless_gcode::{BlockErrorKind, Interpreter, InterpreterError, Parser, ResolveErrorKind};
use boundless_sdk::prelude::*;
use boundless_standard::{
    dialects::{standard, standard_with_coordinates, standard_with_initial_mode},
    gcode::{ProgrammableCoordinates, ProgrammedMotion},
};

/**
 * Build the XYZ axis space.
 */
fn xyz() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap()
}

/**
 * Build the XYZC axis space.
 */
fn xyzc() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .rotary("C")
        .build()
        .unwrap()
}

/**
 * Build a standard dialect over the supplied axis space.
 */
fn dialect(space: &AxisSpace) -> boundless_gcode::Dialect<ProgrammedMotion<'static>> {
    standard(space).unwrap()
}

#[derive(Clone, Copy, Debug, Default)]
struct UniformMmMetric;

impl PathMetric for UniformMmMetric {
    /**
     * Measure the test path in millimeters.
     */
    fn linear_length(
        &self,
        start: &Position,
        target: &Position,
    ) -> Result<PathLength, MetricError> {
        if !start.axis_space().is_compatible(target.axis_space()) {
            return Err(MetricError::IncompatibleAxisSpace);
        }
        let sum: f64 = start
            .as_slice()
            .iter()
            .zip(target.as_slice())
            .map(|(start, target)| (target - start).powi(2))
            .sum();
        PathLength::new(sum.sqrt(), AxisUnit::Millimeters)
    }
}

/**
 * Create a programmed-motion context at the supplied start.
 */
fn context(space: &AxisSpace, start: &[f64]) -> ProgrammedMotion<'static> {
    let position = space.position(start.to_vec()).unwrap();
    ProgrammedMotion::new(position).unwrap()
}

/**
 * Parse and execute one source string.
 */
fn execute_source(
    interpreter: &mut Interpreter<'_, ProgrammedMotion<'static>>,
    source: &str,
    context: &mut ProgrammedMotion<'static>,
) -> Result<(), InterpreterError> {
    let program = Parser::new().parse(source).unwrap();
    interpreter.execute(&program, context).map(|_| ())
}

/**
 * Extract the instruction error code from a program failure.
 */
fn instruction_error_code(error: InterpreterError) -> (&'static str, String) {
    match error {
        InterpreterError::Block { error, .. } => match error.kind() {
            BlockErrorKind::Instruction { error, .. } => ("instruction", error.code().to_owned()),
            BlockErrorKind::Resolve(error) => ("resolve", format!("{:?}", error.kind())),
        },
    }
}

/**
 * Start the executor and drain the queued movements.
 */
fn tick_all(context: &mut ProgrammedMotion<'static>) {
    context.executor_mut().start().unwrap();
    let step = context
        .executor_mut()
        .tick(Duration::from_secs(3600))
        .unwrap();
    assert_eq!(step.snapshot().state(), ExecutionState::Completed);
}

/**
 * Executes the reference program with planned endpoints.
 */
#[test]
fn executes_reference_program_with_planned_endpoints() {
    let space = xyz();
    let dialect = dialect(&space);
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = context(&space, &[0.0, 0.0, 0.0]);
    let program = Parser::new()
        .parse("G90\nG01 X10 Y20 F100\nX30\nG91\nG01 X5 Y-10\nG90\nG01 Y0")
        .unwrap();
    let mut planned = Vec::new();
    for block in program.blocks() {
        interpreter.execute_block(block, &mut context).unwrap();
        planned.push(context.programmed_position().as_slice().to_vec());
    }
    assert_eq!(
        planned,
        [
            vec![0.0, 0.0, 0.0],
            vec![10.0, 20.0, 0.0],
            vec![30.0, 20.0, 0.0],
            vec![30.0, 20.0, 0.0],
            vec![35.0, 10.0, 0.0],
            vec![35.0, 10.0, 0.0],
            vec![35.0, 0.0, 0.0],
        ]
    );
    assert_eq!(context.pending_count(), 4);
    tick_all(&mut context);
    assert_eq!(
        context
            .executor()
            .snapshot()
            .commanded_position()
            .as_slice(),
        &[35.0, 0.0, 0.0]
    );
}

/**
 * Verifies queued movements resolve against planned endpoints.
 */
#[test]
fn queued_movements_resolve_against_planned_endpoints() {
    let space = xyz();
    let dialect = dialect(&space);
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = context(&space, &[0.0, 0.0, 0.0]);
    execute_source(&mut interpreter, "G01 X10 F100", &mut context).unwrap();
    execute_source(&mut interpreter, "G91\nG01 X20", &mut context).unwrap();
    assert_eq!(context.programmed_position().as_slice(), &[30.0, 0.0, 0.0]);
    assert_eq!(context.pending_count(), 2);
    tick_all(&mut context);
    assert_eq!(
        context
            .executor()
            .snapshot()
            .commanded_position()
            .as_slice(),
        &[30.0, 0.0, 0.0]
    );
}

/**
 * Verifies distance change in same block precedes movement.
 */
#[test]
fn distance_change_in_same_block_precedes_movement() {
    let space = xyz();
    let dialect = dialect(&space);
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = context(&space, &[5.0, 0.0, 0.0]);
    execute_source(&mut interpreter, "G01 X10 G91 F100", &mut context).unwrap();
    assert_eq!(context.programmed_position().as_slice(), &[15.0, 0.0, 0.0]);
}

/**
 * Verifies G01 without coordinates does not enqueue.
 */
#[test]
fn g01_without_coordinates_does_not_enqueue() {
    let space = xyz();
    let dialect = dialect(&space);
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = context(&space, &[0.0, 0.0, 0.0]);
    execute_source(&mut interpreter, "G90\nG01", &mut context).unwrap();
    assert_eq!(context.pending_count(), 0);
    assert_eq!(context.programmed_position().as_slice(), &[0.0, 0.0, 0.0]);
}

/**
 * Verifies feed persists and F-only block updates it.
 */
#[test]
fn feed_persists_and_f_only_block_updates_it() {
    let space = xyz();
    let dialect = dialect(&space);
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = context(&space, &[0.0, 0.0, 0.0]);
    execute_source(&mut interpreter, "G01 X1 F100", &mut context).unwrap();
    assert_eq!(context.feed_rate().unwrap().value(), 100.0);
    execute_source(&mut interpreter, "F200", &mut context).unwrap();
    assert_eq!(context.feed_rate().unwrap().value(), 200.0);
    assert_eq!(context.pending_count(), 1);
    execute_source(&mut interpreter, "G01 X2", &mut context).unwrap();
    assert_eq!(context.feed_rate().unwrap().value(), 200.0);
    assert_eq!(context.programmed_position().as_slice(), &[2.0, 0.0, 0.0]);
}

/**
 * Verifies configured initial feed is used when F is omitted.
 */
#[test]
fn configured_initial_feed_is_used_when_f_is_omitted() {
    let space = xyz();
    let dialect = dialect(&space);
    let mut interpreter = Interpreter::new(&dialect);
    let position = space.position([0.0, 0.0, 0.0]).unwrap();
    let mut context = ProgrammedMotion::builder(position)
        .feed_rate(FeedRate::millimeters_per_minute(300.0).unwrap())
        .build()
        .unwrap();
    execute_source(&mut interpreter, "G01 X10", &mut context).unwrap();
    assert_eq!(context.programmed_position().as_slice(), &[10.0, 0.0, 0.0]);
}

/**
 * Verifies missing and invalid feed rates are rejected without enqueueing.
 */
#[test]
fn missing_and_invalid_feed_rates_are_rejected_without_enqueueing() {
    let space = xyz();
    let dialect = dialect(&space);
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = context(&space, &[0.0, 0.0, 0.0]);
    let (kind, code) = instruction_error_code(
        execute_source(&mut interpreter, "G01 X10", &mut context).unwrap_err(),
    );
    assert_eq!(kind, "instruction");
    assert_eq!(code, "boundless.gcode.missing_feed_rate");
    assert_eq!(context.pending_count(), 0);

    let error = execute_source(&mut interpreter, "G01 X10 F0", &mut context).unwrap_err();
    let InterpreterError::Block { error, .. } = error;
    let BlockErrorKind::Resolve(error) = error.kind() else {
        panic!("expected feed validation error");
    };
    assert_eq!(
        error.kind(),
        &ResolveErrorKind::InstructionValidation {
            code: "boundless.gcode.invalid_feed_rate",
        }
    );
    assert_eq!(error.span().column(), 9);
    assert_eq!(error.span().len(), 2);
    assert_eq!(context.pending_count(), 0);
    assert_eq!(context.feed_rate(), None);
}

/**
 * Verifies semantic failure enqueues nothing.
 */
#[test]
fn semantic_failure_enqueues_nothing() {
    let space = xyz();
    let dialect = dialect(&space);
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = context(&space, &[0.0, 0.0, 0.0]);
    let error = execute_source(&mut interpreter, "G01 X10 Q5 F100", &mut context).unwrap_err();
    match error {
        InterpreterError::Block { error, .. } => match error.kind() {
            BlockErrorKind::Resolve(error) => assert!(matches!(
                error.kind(),
                ResolveErrorKind::UnknownParameter { .. }
            )),
            other => panic!("unexpected error: {other:?}"),
        },
    }
    assert_eq!(context.pending_count(), 0);
    assert_eq!(context.programmed_position().as_slice(), &[0.0, 0.0, 0.0]);
}

/**
 * Verifies planning errors are propagated.
 */
#[test]
fn planning_errors_are_propagated() {
    #[derive(Clone, Copy, Debug, Default)]
    struct RejectingMetric;

    impl PathMetric for RejectingMetric {
        /**
         * Measure the test path in millimeters.
         */
        fn linear_length(
            &self,
            _start: &Position,
            _target: &Position,
        ) -> Result<PathLength, MetricError> {
            Err(MetricError::UnsupportedAxisSpace)
        }
    }

    let space = xyz();
    let dialect = dialect(&space);
    let position = space.position([0.0, 0.0, 0.0]).unwrap();
    let mut context = ProgrammedMotion::builder(position)
        .metric(RejectingMetric)
        .build()
        .unwrap();
    let mut interpreter = Interpreter::new(&dialect);
    let (kind, code) = instruction_error_code(
        execute_source(&mut interpreter, "G01 X10 F100", &mut context).unwrap_err(),
    );
    assert_eq!(kind, "instruction");
    assert_eq!(code, "boundless.gcode.linear_motion_failed");
    assert_eq!(context.feed_rate(), None);
    assert_eq!(context.pending_count(), 0);
}

/**
 * Verifies same G01 drives a four-coordinate machine with an explicit metric.
 */
#[test]
fn same_g01_drives_a_four_coordinate_machine_with_an_explicit_metric() {
    let space = xyzc();
    let dialect = dialect(&space);
    let position = space.position([0.0, 0.0, 0.0, 0.0]).unwrap();
    let mut context = ProgrammedMotion::builder(position)
        .metric(UniformMmMetric)
        .build()
        .unwrap();
    let mut interpreter = Interpreter::new(&dialect);
    execute_source(&mut interpreter, "G01 X10 C90 F100", &mut context).unwrap();
    assert_eq!(
        context.programmed_position().as_slice(),
        &[10.0, 0.0, 0.0, 90.0]
    );
    assert_eq!(context.pending_count(), 1);
}

/**
 * Verifies every reference configuration executes the same G01.
 */
#[test]
fn every_reference_configuration_executes_the_same_g01() {
    let configurations = [
        ("XYZ", xyz()),
        ("XYZC", xyzc()),
        (
            "XYZAC",
            AxisSpace::builder()
                .linear("X")
                .linear("Y")
                .linear("Z")
                .rotary("A")
                .rotary("C")
                .build()
                .unwrap(),
        ),
        (
            "XYUV",
            AxisSpace::builder()
                .linear("X")
                .linear("Y")
                .linear("U")
                .linear("V")
                .build()
                .unwrap(),
        ),
        (
            "custom",
            AxisSpace::builder()
                .linear("AXISX")
                .linear("AXISY")
                .rotary("ROTARY")
                .build()
                .unwrap(),
        ),
    ];
    for (name, space) in configurations {
        let coordinates = ProgrammableCoordinates::from_axis_space(&space).unwrap();
        let addresses: Vec<String> = coordinates
            .iter()
            .take(3)
            .map(|coordinate| coordinate.address().as_str().to_owned())
            .collect();
        let dialect = standard_with_coordinates::<ProgrammedMotion<'static>>(coordinates).unwrap();
        let start = vec![0.0; space.dimension()];
        let mut context = ProgrammedMotion::builder(space.position(start).unwrap())
            .metric(UniformMmMetric)
            .build()
            .unwrap();
        let source = format!(
            "G01 {}10 {}5 {}20 F100",
            addresses[0], addresses[1], addresses[2]
        );
        execute_source(&mut Interpreter::new(&dialect), &source, &mut context)
            .unwrap_or_else(|error| panic!("{name}: {error}"));
        assert_eq!(
            &context.programmed_position().as_slice()[..3],
            &[10.0, 5.0, 20.0],
            "{name}"
        );
    }
}

/**
 * Verifies initial incremental mode is configured in the standard dialect.
 */
#[test]
fn initial_incremental_mode_is_configured_in_the_standard_dialect() {
    let space = xyz();
    let coordinates = ProgrammableCoordinates::from_axis_space(&space).unwrap();
    let dialect = standard_with_initial_mode::<ProgrammedMotion<'static>>(
        coordinates,
        DistanceMode::Incremental,
    )
    .unwrap();
    assert_eq!(
        dialect
            .initial_state()
            .active_by_name("distance")
            .unwrap()
            .to_string(),
        "G91"
    );
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = context(&space, &[5.0, 0.0, 0.0]);
    assert_eq!(context.distance_mode(), DistanceMode::Absolute);
    for instruction in dialect.initial_instructions() {
        instruction.initialize(&mut context);
    }
    assert_eq!(context.distance_mode(), DistanceMode::Incremental);
    execute_source(&mut interpreter, "G01 X10 F100", &mut context).unwrap();
    execute_source(&mut interpreter, "G01 X10", &mut context).unwrap();
    assert_eq!(context.programmed_position().as_slice(), &[25.0, 0.0, 0.0]);

    let absolute_dialect = standard::<ProgrammedMotion<'static>>(&space).unwrap();
    for instruction in absolute_dialect.initial_instructions() {
        instruction.initialize(&mut context);
    }
    assert_eq!(context.distance_mode(), DistanceMode::Absolute);
}

/**
 * Verifies G90 and G91 cannot coexist in one block.
 */
#[test]
fn g90_and_g91_cannot_coexist_in_one_block() {
    let space = xyz();
    let dialect = dialect(&space);
    let mut interpreter = Interpreter::new(&dialect);
    let mut context = context(&space, &[0.0, 0.0, 0.0]);
    let error = execute_source(&mut interpreter, "G90 G91", &mut context).unwrap_err();
    match error {
        InterpreterError::Block { error, .. } => match error.kind() {
            BlockErrorKind::Resolve(error) => assert!(matches!(
                error.kind(),
                ResolveErrorKind::ModalConflict { .. }
            )),
            other => panic!("unexpected error: {other:?}"),
        },
    }
}
