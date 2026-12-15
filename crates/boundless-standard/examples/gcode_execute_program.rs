use std::time::Duration;

use boundless_gcode::{Interpreter, Parser};
use boundless_sdk::prelude::*;
use boundless_standard::gcode::{ProgrammableCoordinates, ProgrammedMotion, standard_dialect};

/**
 * Run the execute program example.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
    let coordinates = ProgrammableCoordinates::from_axis_space(&axes)?;
    let dialect = standard_dialect::<ProgrammedMotion<'static>>(coordinates)?;
    let program =
        Parser::new().parse("G90\nG01 X10 Y20 F100\nX30\nG91\nG01 X5 Y-10\nG90\nG01 Y0")?;

    let initial = axes.position([0.0, 0.0])?;
    let mut machine = ProgrammedMotion::new(initial)?;
    let mut interpreter = Interpreter::new(&dialect);
    let report = interpreter.execute(&program, &mut machine)?;
    println!(
        "executed {} blocks and queued {} movements",
        report.blocks_executed(),
        machine.pending_count()
    );
    println!(
        "planned endpoint: {:?}",
        machine.programmed_position().as_slice()
    );

    machine.executor_mut().start()?;
    machine.executor_mut().tick(Duration::from_secs(60))?;
    println!(
        "committed endpoint: {:?}",
        machine
            .executor()
            .snapshot()
            .commanded_position()
            .as_slice()
    );
    Ok(())
}
