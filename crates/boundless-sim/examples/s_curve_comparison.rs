//! Run with stdout redirected to a CSV file. Summaries go to stderr.
//! This diagnostic table supplements the versioned simulator trace.

use std::{
    io::{self, Write},
    num::NonZeroUsize,
    time::Duration,
};

use boundless_sdk::prelude::*;
use boundless_sim::drive_executor;
use boundless_standard::{
    ExactStopLookAhead, ForwardBackwardLookAhead, SCurveMotionLaw, TimedMovementPrimitive,
    TrapezoidalProfileGenerator,
};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/**
 * Compare the same XYZ program with and without a finite jerk requirement.
 * Each row refers to one axis of one movement at a global logical timestamp.
 */
fn main() -> Result<()> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()?;
    let mut output = io::BufWriter::new(io::stdout().lock());
    writeln!(
        output,
        "law,strategy,movement,time_ns,phase,u,axis,position_mm,velocity_mm_s,acceleration_mm_s2,jerk_mm_s3"
    )?;
    let mut start = axes.position([0.0; 3])?;
    let mut blocks = Vec::new();
    // Two connected collinear moves, a mandatory stop and a short return.
    for (point, feed) in [
        ([100.0, 50.0, 25.0], 80.0),
        ([200.0, 100.0, 50.0], 45.0),
        ([199.0, 100.0, 50.0], 100.0),
    ] {
        let target = axes.position(point)?;
        blocks.push(MotionBlock::new(
            LinearPath::new(start, target.clone())?,
            FeedRate::millimeters_per_second(feed)?,
        ));
        start = target;
    }
    for (name, law, jerk_limited) in [
        ("s_curve", &SCurveMotionLaw as &dyn MotionLaw, true),
        ("trapezoid", &TrapezoidalProfileGenerator, false),
    ] {
        let mut builder = AxisKinematicLimits::builder(axes.clone());
        for (axis, v, a, b, j) in [
            ("X", 60.0, 100.0, 120.0, 1000.0),
            ("Y", 25.0, 65.0, 50.0, 600.0),
            ("Z", 20.0, 30.0, 35.0, 200.0),
        ] {
            // The trapezoid cannot honor a finite jerk constraint. Opt out
            // explicitly only for this comparison.
            builder = builder.axis(
                axis,
                AxisKinematicLimit::new(Some(v), Some(a), Some(b), jerk_limited.then_some(j))?,
            );
        }
        let limits = builder.build()?;
        for (strategy_name, strategy) in [
            (
                "continuous",
                &ForwardBackwardLookAhead as &dyn LookAheadStrategy,
            ),
            ("stop", &ExactStopLookAhead),
        ] {
            let plan = MotionPlanner::new().plan_sequence(&blocks, &limits, law, strategy)?;
            eprintln!(
                "{name} {strategy_name} {:?} mm/s in {:?}",
                plan.boundary_velocities(),
                plan.duration()
            );
            let mut executor = MotionExecutor::new(axes.position([0.0; 3])?)?;
            TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
            executor.start()?;
            let mut times = vec![Duration::ZERO];
            let outcome = drive_executor(
                &mut executor,
                Duration::from_millis(1),
                NonZeroUsize::new(100_000).unwrap(),
                |step| {
                    times.push(step.snapshot().execution_time());
                },
            )?;
            assert!(outcome.is_complete());
            assert_eq!(outcome.snapshot().commanded_position(), &start);
            assert_eq!(outcome.snapshot().execution_time(), plan.duration());
            // Include both one-sided observations at every off-grid junction.
            let mut origin = Duration::ZERO;
            for (index, movement) in plan.movements().iter().enumerate() {
                let end = plan.end_times()[index];
                let interior = &times
                    [times.partition_point(|t| *t <= origin)..times.partition_point(|t| *t < end)];
                for time in std::iter::once(origin)
                    .chain(interior.iter().copied())
                    .chain([end])
                {
                    write_sample(
                        &mut output,
                        name,
                        strategy_name,
                        index,
                        movement,
                        time,
                        time - origin,
                    )?;
                }
                origin = end;
            }
        }
    }
    output.flush()?;
    Ok(())
}

/**
 * Classify each analytical sample by acceleration and jerk. At a join
 * use the adjacent ramp on the profile's documented side.
 */
fn phase(sample: ProfileSample, final_sample: bool) -> &'static str {
    let Some(a) = sample.acceleration() else {
        return "unknown";
    };
    match sample.jerk() {
        Some(j) if j > 0.0 => {
            if a < 0.0 || final_sample {
                "release_brake"
            } else {
                "raise_acceleration"
            }
        }
        Some(j) if j < 0.0 => {
            if a > 0.0 || final_sample {
                "release_acceleration"
            } else {
                "raise_brake"
            }
        }
        _ if a > 0.0 => "accelerate",
        _ if a < 0.0 => "brake",
        _ => "coast",
    }
}

/**
 * Read the planned analytical derivatives at the executor's logical time.
 * Leave trapezoidal jerk blank even where a phase has constant acceleration.
 */
fn write_sample(
    output: &mut impl Write,
    law: &str,
    strategy: &str,
    index: usize,
    movement: &TimedMovement,
    time: Duration,
    local: Duration,
) -> Result<()> {
    let sample = movement.sample_at(local)?;
    let profile = *sample.profile_sample();
    let phase = phase(profile, local == movement.duration());
    let velocity = sample
        .commanded_velocity()
        .ok_or("missing affine velocity")?;
    let acceleration = movement
        .axis_acceleration_at(local)?
        .ok_or("missing affine acceleration")?;
    let jerk = movement.axis_jerk_at(local)?;
    for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
        let value = velocity.axis_velocities()[i].ok_or("unrepresentable velocity")?;
        write!(
            output,
            "{law},{strategy},{index},{},{phase},{},{axis},{},{value},{},",
            time.as_nanos(),
            profile.progress(),
            sample.position().as_slice()[i],
            acceleration[i]
        )?;
        if law == "s_curve" {
            write!(output, "{}", jerk.as_ref().ok_or("missing affine jerk")?[i])?;
        }
        writeln!(output)?;
    }
    Ok(())
}
