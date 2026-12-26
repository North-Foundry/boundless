mod sampling;
use std::time::Duration;

use boundless_sdk::prelude::*;

use boundless_standard::TrapezoidalProfileGenerator;

/**
 * Plan, sample, and inspect a trapezoidal coordinated movement.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
    let start = axes.position([0.0, 0.0])?;
    let target = axes.position([100.0, 50.0])?;
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(100.0)?
                .with_acceleration(1000.0)?
                .with_deceleration(1000.0)?,
        )
        .axis(
            "Y",
            AxisKinematicLimit::default()
                .with_velocity(50.0)?
                .with_acceleration(500.0)?
                .with_deceleration(500.0)?,
        )
        .build()?;
    let movement = MotionPlanner::new().plan_linear_constrained(
        start,
        target,
        FeedRate::millimeters_per_second(100.0)?,
        &limits,
        &TrapezoidalProfileGenerator,
    )?;
    println!(
        "planned duration {:?}, measured length {:?}",
        movement.duration(),
        movement.path_length().map(PathLength::value)
    );

    let movements = [movement];
    sampling::print_samples(&movements, Duration::from_millis(5))?;
    Ok(())
}
