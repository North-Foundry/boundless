use std::time::Duration;

use boundless_gcode::{
    BlockErrorKind, Dialect, Interpreter, InterpreterError, Parser, ResolveErrorKind,
};
use boundless_sdk::prelude::*;
use boundless_standard::gcode::{ProgrammableCoordinates, ProgrammedMotion, standard_dialect};

/**
 * Build a one-axis programmed-motion context and its standard dialect.
 */
fn setup() -> (
    Dialect<ProgrammedMotion<'static>>,
    ProgrammedMotion<'static>,
) {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let coordinates = ProgrammableCoordinates::from_axis_space(&axes).unwrap();
    let dialect = standard_dialect::<ProgrammedMotion<'static>>(coordinates).unwrap();
    let machine = ProgrammedMotion::new(axes.position([0.0]).unwrap()).unwrap();
    (dialect, machine)
}

/**
 * Execute a source string through the configured interpreter.
 */
fn execute(
    dialect: &Dialect<ProgrammedMotion<'static>>,
    machine: &mut ProgrammedMotion<'static>,
    source: &str,
) -> Result<(), InterpreterError> {
    let program = Parser::new().parse(source).unwrap();
    Interpreter::new(dialect)
        .execute(&program, machine)
        .map(|_| ())
}

/**
 * Verify G04 holds the commanded position for the requested duration.
 */
#[test]
fn dwell_holds_position_for_the_requested_duration() {
    let (dialect, mut machine) = setup();
    let start = machine.programmed_position().clone();
    execute(&dialect, &mut machine, "G04 P0.25").unwrap();
    assert_eq!(machine.pending_count(), 1);
    machine.executor_mut().start().unwrap();

    let running = machine
        .executor_mut()
        .tick(Duration::from_millis(200))
        .unwrap();
    assert_eq!(running.snapshot().commanded_position(), &start);
    assert_eq!(running.snapshot().state(), ExecutionState::Running);

    let completed = machine
        .executor_mut()
        .tick(Duration::from_millis(50))
        .unwrap();
    assert_eq!(completed.snapshot().commanded_position(), &start);
    assert_eq!(completed.snapshot().state(), ExecutionState::Completed);
}

/**
 * Verify G04 delays the following movement and leaves modal state unchanged.
 */
#[test]
fn dwell_precedes_the_next_move_and_preserves_modal_state() {
    let (dialect, mut machine) = setup();
    execute(&dialect, &mut machine, "G90\nG04 P0.25\nG01 X1 F60").unwrap();
    assert_eq!(machine.programmed_position().as_slice(), &[1.0]);
    assert_eq!(
        machine.distance_mode(),
        boundless_sdk::DistanceMode::Absolute
    );
    assert_eq!(machine.feed_rate().map(|feed| feed.value()), Some(60.0));
    assert_eq!(machine.pending_count(), 2);

    machine.executor_mut().start().unwrap();
    let waiting = machine
        .executor_mut()
        .tick(Duration::from_millis(200))
        .unwrap();
    assert_eq!(waiting.snapshot().commanded_position().as_slice(), &[0.0]);

    for _ in 0..200 {
        let step = machine
            .executor_mut()
            .tick(Duration::from_millis(10))
            .unwrap();
        if step.snapshot().state() == ExecutionState::Completed {
            break;
        }
    }
    assert_eq!(
        machine
            .executor()
            .snapshot()
            .commanded_position()
            .as_slice(),
        &[1.0]
    );
    assert_eq!(
        machine.executor().snapshot().state(),
        ExecutionState::Completed
    );
}

/**
 * Verify missing, zero, and negative dwell times fail without queueing work.
 */
#[test]
fn rejects_missing_zero_and_negative_dwell_times() {
    let (dialect, mut machine) = setup();
    let missing = execute(&dialect, &mut machine, "G04").unwrap_err();
    let InterpreterError::Block { error, .. } = missing;
    let BlockErrorKind::Resolve(resolve) = error.kind() else {
        panic!("expected resolution error");
    };
    assert!(matches!(
        resolve.kind(),
        ResolveErrorKind::MissingRequiredParameter { .. }
    ));

    for source in ["G04 P0", "G04 P-1"] {
        let error = execute(&dialect, &mut machine, source).unwrap_err();
        let InterpreterError::Block { error, .. } = error;
        let BlockErrorKind::Instruction { error, .. } = error.kind() else {
            panic!("expected instruction error");
        };
        assert_eq!(error.code(), "boundless.gcode.invalid_dwell_time");
    }
    assert_eq!(machine.pending_count(), 0);
}
