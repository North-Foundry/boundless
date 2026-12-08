use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{LinearMovement, TrapezoidalProfileGenerator};

/**
 * Execute a constrained multidimensional movement and inspect its diagnostics.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()?;
    let start = axes.position([0.0, 0.0, 0.0])?;
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(120.0)?
                .with_acceleration(1500.0)?
                .with_deceleration(1500.0)?,
        )
        .axis(
            "Y",
            AxisKinematicLimit::default()
                .with_velocity(80.0)?
                .with_acceleration(1000.0)?
                .with_deceleration(1000.0)?,
        )
        .axis(
            "Z",
            AxisKinematicLimit::default()
                .with_velocity(60.0)?
                .with_acceleration(800.0)?
                .with_deceleration(800.0)?,
        )
        .build()?;

    let mut executor = MotionExecutor::new(start)?;
    executor.enqueue(
        LinearMovement::builder()
            .axis("X", 120.0)
            .axis("Y", 60.0)
            .timing(FeedRate::millimeters_per_second(134.164_078_649_987_37)?)
            .kinematic_limits(limits)
            .profile_generator(TrapezoidalProfileGenerator)
            .build()?,
    )?;
    executor.start()?;

    for tick in 0..20 {
        let step = executor.tick(Duration::from_millis(100))?;
        let snapshot = step.snapshot();
        let coordinates = snapshot.commanded_position().as_slice();
        let velocity = snapshot.commanded_velocity().map_or_else(
            || "unavailable".to_owned(),
            |velocity| format!("{:?}", velocity.axis_velocities()),
        );
        println!(
            "tick {tick} at {:?}: position {coordinates:?}, velocity {velocity}",
            snapshot.execution_time()
        );
        if snapshot.state() == ExecutionState::Completed {
            assert_eq!(coordinates, [120.0, 60.0, 0.0]);
            println!("constrained movement completed with instantaneous diagnostics");
            return Ok(());
        }
    }
    Err("constrained movement did not complete".into())
}
