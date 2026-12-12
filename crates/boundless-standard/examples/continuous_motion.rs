use boundless_sdk::prelude::*;
use boundless_standard::{
    ForwardBackwardLookAhead, TimedMovementPrimitive, TrapezoidalProfileGenerator,
};

/**
 * Plan three feed requests together, then execute them with one logical budget.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("slide").build()?;
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis(
            "slide",
            AxisKinematicLimit::default()
                .with_velocity(120.0)?
                .with_acceleration(200.0)?
                .with_deceleration(200.0)?,
        )
        .build()?;
    let mut blocks = Vec::new();
    let mut start = axes.position([0.0])?;
    for (target, feed) in [(100.0, 100.0), (200.0, 50.0), (300.0, 80.0)] {
        let end = axes.position([target])?;
        let path = LinearPath::new(start, end.clone())?;
        blocks.push(MotionBlock::new(
            path,
            FeedRate::millimeters_per_second(feed)?,
        ));
        start = end;
    }
    let plan = MotionPlanner::new().plan_sequence(
        &blocks,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    println!(
        "Junctions {:?} mm/s, duration {:?}",
        plan.boundary_velocities(),
        plan.duration()
    );
    let mut executor = MotionExecutor::new(axes.position([0.0])?)?;
    TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let step = executor.tick(plan.duration())?;
    assert_eq!(step.snapshot().state(), ExecutionState::Completed);
    assert_eq!(step.snapshot().commanded_position(), &start);
    assert_eq!(step.consumed_time(), plan.duration());
    Ok(())
}
