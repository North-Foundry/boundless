//! A bounded virtual host that can run out of input without ending the program.

use std::{error::Error, time::Duration};

use boundless_sdk::prelude::*;
use boundless_standard::{AdaptiveWindow, ForwardBackwardLookAhead, SCurveMotionLaw};

/**
 * Generate just the next resolved movement, changing feed on the same axis.
 */
fn block(axes: &AxisSpace, index: usize) -> Result<MotionBlock, Box<dyn Error>> {
    let point = |i: usize| axes.position([i as Scalar / 4.0]);
    Ok(MotionBlock::new(
        LinearPath::new(point(index)?, point(index + 1)?)?,
        FeedRate::millimeters_per_second(if index % 17 < 3 { 4.0 } else { 20.0 })?,
    ))
}

/**
 * Service outside ticks. Preserve unused budgets across bounded outcomes,
 * ending the current virtual cycle early when the queue drains to rest.
 */
fn main() -> Result<(), Box<dyn Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let limit = AxisKinematicLimit::default()
        .with_velocity(40.0)?
        .with_acceleration(180.0)?
        .with_deceleration(135.0)?
        .with_jerk(4_000.0)?;
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis("X", limit)
        .build()?;
    let planner = MotionPlanner::new();
    let policy = AdaptiveWindow {
        target_horizon: Duration::from_millis(250),
        commit_horizon: Duration::from_millis(20),
    };
    let mut stream = StreamingPlanner::new(
        MotionExecutor::new(axes.position([0.0])?)?,
        &planner,
        &limits,
        &SCurveMotionLaw,
        &ForwardBackwardLookAhead,
        &policy,
        StreamingConfig {
            capacity: 16,
            certification: true,
            execution: ExecutionCapacities {
                events: 5,
                proposals: 1,
                retirements: 2,
                transitions: 2,
                velocity: true,
            },
        },
    )?;
    let mut produced = 0;
    let mut completed = 0;
    let mut elapsed = Duration::ZERO;
    let mut previous = 0.0;
    for _ in 0..10_000 {
        if stream.input_state() == StreamInput::Open {
            for _ in 0..stream.remaining_capacity().min(4) {
                let id = stream.push(block(&axes, produced)?)?;
                assert_eq!(id, produced as u64);
                produced += 1;
                match produced {
                    31 => stream.starve()?,
                    65 => stream.synchronize()?,
                    100 => stream.finish()?,
                    _ => continue,
                }
                break;
            }
        }
        stream.service()?;
        let mut budget = Duration::from_millis(10);
        loop {
            let step = stream.tick_prepared(budget)?;
            if step.outcome() == PreparedOutcome::Faulted {
                return Err(
                    format!("fault at {:?}, {:?}", step.execution_time(), step.fault()).into(),
                );
            }
            elapsed += step.consumed_time();
            assert_eq!(elapsed, step.execution_time());
            let x = step.commanded_position().as_slice()[0];
            assert!(x >= previous);
            previous = x;
            for (index, event) in step.events().iter().enumerate() {
                if matches!(event, PreparedEvent::PrimitiveCompleted { .. }) {
                    completed += 1;
                    assert_eq!(
                        step.completion_position(index).unwrap().as_slice(),
                        [completed as Scalar / 4.0]
                    );
                }
            }
            budget = step.remaining_time();
            let done = step.outcome() == PreparedOutcome::Complete;
            stream.reclaim();
            if done {
                break;
            }
        }
        if stream.is_empty() {
            println!(
                "{:?} after {completed} blocks at {elapsed:?}, X = {previous} mm",
                stream.input_state()
            );
            if stream.is_complete() {
                break;
            }
            stream.resume_input()?;
        }
    }
    assert!(stream.is_complete());
    assert_eq!(completed, 100);
    assert_eq!(previous, 25.0);
    println!("{:?}", stream.stats());
    Ok(())
}
