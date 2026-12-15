use std::time::Duration;

use boundless_gcode::{Interpreter, Parser};
use boundless_sdk::prelude::*;
use boundless_standard::LinearMovement;
use boundless_standard::gcode::{ProgrammableCoordinates, ProgrammedMotion, standard_dialect};

/**
 * Verify G01 and LinearMovement produce the same planned trajectory for one move.
 */
#[test]
fn g01_and_linear_movement_share_the_same_linear_plan() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let start = axes.position([0.0, 0.0]).unwrap();
    let target = axes.position([12.0, -4.0]).unwrap();
    let feed = FeedRate::new(600.0, FeedUnit::MillimetersPerMinute).unwrap();

    let coordinates = ProgrammableCoordinates::from_axis_space(&axes).unwrap();
    let dialect = standard_dialect::<ProgrammedMotion<'static>>(coordinates).unwrap();
    let program = Parser::new().parse("G90\nG01 X12 Y-4 F600").unwrap();
    let mut gcode = ProgrammedMotion::new(start.clone()).unwrap();
    Interpreter::new(&dialect)
        .execute(&program, &mut gcode)
        .unwrap();
    gcode.executor_mut().start().unwrap();

    let mut linear = MotionExecutor::new(start).unwrap();
    linear
        .enqueue(
            LinearMovement::builder()
                .target(AxisTarget::new("X", 12.0))
                .target(AxisTarget::new("Y", -4.0))
                .timing(feed)
                .build()
                .unwrap(),
        )
        .unwrap();
    linear.start().unwrap();

    for budget in [Duration::from_millis(100), Duration::from_millis(250)] {
        let gcode_step = gcode.executor_mut().tick(budget).unwrap();
        let linear_step = linear.tick(budget).unwrap();
        assert_eq!(
            gcode_step.snapshot().commanded_position(),
            linear_step.snapshot().commanded_position()
        );
        assert_eq!(
            gcode_step
                .snapshot()
                .commanded_velocity()
                .unwrap()
                .axis_velocities(),
            linear_step
                .snapshot()
                .commanded_velocity()
                .unwrap()
                .axis_velocities()
        );
    }

    let gcode_end = gcode.executor_mut().tick(Duration::from_secs(10)).unwrap();
    let linear_end = linear.tick(Duration::from_secs(10)).unwrap();
    assert_eq!(gcode_end.snapshot().commanded_position(), &target);
    assert_eq!(linear_end.snapshot().commanded_position(), &target);
}
