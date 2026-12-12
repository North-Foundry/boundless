use boundless_sdk::prelude::*;
use boundless_sim::drive_executor;
use boundless_standard::{
    CircularBlendingStrategy, ForwardBackwardLookAhead, TimedMovementPrimitive,
    TrapezoidalProfileGenerator,
};
use std::{num::NonZeroUsize, time::Duration};

type ExampleResult = Result<(), Box<dyn std::error::Error>>;

/**
 * Compare typed equivalents of exact stop, exact path and bounded blending.
 * Pass --samples to emit the full time series without changing trace v2.
 */
fn main() -> ExampleResult {
    let flat = [
        [0., 0., 0.],
        [50., 0., 0.],
        [100., 0., 0.],
        [100., 100., 0.],
        [150., 100., 0.],
    ];
    run("exact stop", &flat, PathControl::ExactStop)?;
    run("exact path", &flat, PathControl::ExactPath)?;
    for distance in [0.01, 0.1] {
        run(
            "connected corners",
            &flat,
            PathControl::Blend {
                tolerance: PathTolerance::new(distance)?,
            },
        )?;
    }
    run(
        "oblique plane",
        &[[0., 0., 0.], [20., 20., 10.], [10., 40., 35.]],
        PathControl::Blend {
            tolerance: PathTolerance::new(0.05)?,
        },
    )
}

/**
 * Drive the protected plan on the existing virtual clock. Check every
 * observed position against independent random access by logical time.
 */
fn run(label: &str, points: &[[Scalar; 3]], control: PathControl) -> ExampleResult {
    let axes = AxisSpace::builder()
        .linear("slide")
        .linear("cross")
        .linear("lift")
        .build()?;
    let limit = AxisKinematicLimit::default()
        .with_acceleration(200.)?
        .with_deceleration(180.)?
        .with_velocity(100.)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit; 3])?;
    let feed = FeedRate::millimeters_per_minute(6000.)?;
    let mut blocks = Vec::new();
    for pair in points.windows(2) {
        let line = LinearPath::new(axes.position(pair[0])?, axes.position(pair[1])?)?;
        blocks.push(MotionBlock::new(line, feed).with_path_control(control));
    }
    let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    let plan = MotionPlanner::new().plan_geometry(
        &geometry,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    println!(
        "{label} {control:?} programmed {points:?} at {} mm/s",
        feed.per_second()
    );
    println!(
        "  decisions {:?}, speeds {:?} mm/s",
        geometry.diagnostics(),
        plan.boundary_velocities()
    );
    for (index, movement) in plan.movements().iter().enumerate() {
        println!(
            "  {:?} {:?} -> {:?}, cap {} mm/s, end {} ns",
            geometry.sources()[index],
            movement.start().as_slice(),
            movement.target().as_slice(),
            geometry.segments()[index].feed().per_second(),
            plan.end_times()[index].as_nanos()
        );
    }
    let mut executor = MotionExecutor::new(axes.position(points[0])?)?;
    TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let verbose = std::env::args().any(|arg| arg == "--samples");
    let outcome = drive_executor(
        &mut executor,
        Duration::from_millis(1),
        NonZeroUsize::new(100_000).unwrap(),
        |step| {
            let snapshot = step.snapshot();
            let elapsed = snapshot.execution_time();
            let sample = plan.sample_at(elapsed).unwrap();
            assert_eq!(snapshot.commanded_position(), sample.position());
            if verbose {
                let i = plan.end_times().partition_point(|&end| end < elapsed);
                let local = if i == 0 {
                    elapsed
                } else {
                    elapsed - plan.end_times()[i - 1]
                };
                let acceleration = plan.movements()[i].axis_acceleration_at(local).unwrap();
                println!(
                    "  t={} ns segment={i} position={:?} velocity={:?} acceleration={acceleration:?}",
                    elapsed.as_nanos(),
                    sample.position().as_slice(),
                    sample.commanded_velocity()
                );
            }
        },
    )?;
    assert!(outcome.is_complete());
    assert_eq!(outcome.snapshot().execution_time(), plan.duration());
    assert_eq!(
        outcome.snapshot().commanded_position().as_slice(),
        points.last().unwrap()
    );
    println!("  {} ticks, elapsed {:?}", outcome.ticks(), plan.duration());
    Ok(())
}
