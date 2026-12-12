use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, ForwardBackwardLookAhead, TimedMovementPrimitive,
    TrapezoidalProfileGenerator,
};

/**
 * Plan and execute two tangent corners with one coordinated trapezoidal law.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()?;
    let limit = AxisKinematicLimit::default()
        .with_velocity(100.0)?
        .with_acceleration(200.0)?
        .with_deceleration(200.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit; 3])?;
    let feed = FeedRate::millimeters_per_minute(6000.0)?;
    let mode = PathControl::Blend {
        tolerance: PathTolerance::new(0.01)?,
    };
    let points = [
        [0., 0., 0.],
        [100., 0., 0.],
        [100., 100., 0.],
        [150., 100., 50.],
    ];
    let mut blocks = Vec::new();
    for pair in points.windows(2) {
        let line = LinearPath::new(axes.position(pair[0])?, axes.position(pair[1])?)?;
        blocks.push(MotionBlock::new(line, feed).with_path_control(mode));
    }
    let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    let plan = MotionPlanner::new().plan_geometry(
        &geometry,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    let mut executor = MotionExecutor::new(axes.position(points[0])?)?;
    let ids = TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let step = executor.tick(plan.duration())?;
    assert_eq!(step.snapshot().commanded_position().as_slice(), &points[3]);
    assert_eq!(step.consumed_time(), plan.duration());
    println!(
        "{:?} in {:?}, junction speeds {:?} mm/s",
        geometry.diagnostics(),
        plan.duration(),
        plan.boundary_velocities()
    );
    for (index, id) in ids.iter().enumerate() {
        println!(
            "{id:?} {:?} ends at {:?}",
            plan.source(index),
            plan.end_times()[index]
        );
    }
    Ok(())
}
