//! Compare bounded cyclic interpolation with the simulator's owned observations.

use std::{num::NonZeroUsize, time::Duration};

use boundless_sdk::prelude::*;
use boundless_sim::drive_executor;
use boundless_standard::{
    CircularBlendingStrategy, ForwardBackwardLookAhead, SCurveMotionLaw, TimedMovementPrimitive,
    TrapezoidalProfileGenerator,
};

const CYCLE: Duration = Duration::from_millis(1);
type ExampleResult = Result<(), Box<dyn std::error::Error>>;

/**
 * Plan one Cartesian program with affine jerk limits, then permit circular
 * blending under a trapezoid without a jerk constraint.
 */
fn main() -> ExampleResult {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()?;
    let points = [
        [0., 0., 0.],
        [20., 10., 5.],
        [40., 20., 10.],
        [30., 40., 10.],
    ];
    for (label, law, blend) in [
        ("S-curve", &SCurveMotionLaw as &dyn MotionLaw, false),
        ("blended trapezoid", &TrapezoidalProfileGenerator, true),
    ] {
        let control = if blend {
            PathControl::Blend {
                tolerance: PathTolerance::new(0.1)?,
            }
        } else {
            PathControl::ExactPath
        };
        let mut blocks = Vec::new();
        for pair in points.windows(2) {
            blocks.push(
                MotionBlock::new(
                    LinearPath::new(axes.position(pair[0])?, axes.position(pair[1])?)?,
                    FeedRate::millimeters_per_second(40.)?,
                )
                .with_path_control(control),
            );
        }
        let mut limits = AxisKinematicLimits::builder(axes.clone());
        for (axis, speed, acceleration, jerk) in [
            ("X", 60., 120., 1000.),
            ("Y", 50., 100., 800.),
            ("Z", 20., 60., 400.),
        ] {
            limits = limits.axis(
                axis,
                AxisKinematicLimit::new(
                    Some(speed),
                    Some(acceleration),
                    Some(acceleration),
                    (!blend).then_some(jerk),
                )?,
            );
        }
        let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
        let plan = MotionPlanner::new().plan_geometry(
            &geometry,
            &limits.build()?,
            law,
            &ForwardBackwardLookAhead,
        )?;
        if blend {
            assert!(plan.movements().len() > blocks.len());
        }
        run(label, &plan)?;
    }
    Ok(())
}

/**
 * Collect reference commands with the ordinary simulator before entering
 * the prepared loop. Only the comparison needs this allocating first pass.
 */
fn run(label: &str, plan: &MotionPlan) -> ExampleResult {
    let initial = plan.movements()[0].start();
    let mut reference = MotionExecutor::new(initial.clone())?;
    TimedMovementPrimitive::enqueue_plan(&mut reference, plan)?;
    reference.start()?;
    let mut commands = Vec::new();
    let simulation = drive_executor(
        &mut reference,
        CYCLE,
        NonZeroUsize::new(100_000).unwrap(),
        |step| {
            commands.push(step.snapshot().clone());
        },
    )?;
    assert!(simulation.is_complete());

    let mut executor = MotionExecutor::new(initial.clone())?;
    let ids = TimedMovementPrimitive::enqueue_plan(&mut executor, plan)?;
    executor.prepare(ExecutionCapacities {
        events: 2 * ids.len() + 1,
        proposals: 1,
        retirements: ids.len(),
        transitions: ids.len(),
        velocity: true,
    })?;
    executor.start()?;
    let mut completed = 0;
    let mut peak: Scalar = 0.;
    for command in &commands {
        let step = executor.tick_prepared(CYCLE)?;
        match step.outcome() {
            PreparedOutcome::Complete => {}
            PreparedOutcome::Faulted => return Err("execution faulted".into()),
            _ => return Err("insufficient capacity for this finite plan".into()),
        }
        assert_eq!(
            step.commanded_position().as_slice(),
            command.commanded_position().as_slice()
        );
        assert_eq!(step.commanded_velocity(), command.commanded_velocity());
        if let Some(velocity) = step.commanded_velocity() {
            for value in velocity.axis_velocities().iter().flatten() {
                peak = peak.max(value.abs());
            }
        }
        for event in step.events() {
            if let PreparedEvent::PrimitiveCompleted { primitive_id, .. } = event {
                assert_eq!(*primitive_id, ids[completed]);
                assert!(plan.source(completed).is_some());
                completed += 1;
            }
        }
    }
    let final_state = executor.snapshot();
    assert_eq!(final_state.state(), ExecutionState::Completed);
    assert_eq!(final_state.execution_time(), plan.duration());
    assert_eq!(
        final_state.commanded_position(),
        plan.movements().last().unwrap().target()
    );
    assert_eq!(completed, ids.len());
    assert_eq!(executor.reclaim_retired(), completed);
    println!(
        "{label}, {completed} movements in {} cycles, peak sampled component {peak:.3} mm/s, endpoint {:?} mm",
        commands.len(),
        final_state.commanded_position().as_slice()
    );
    Ok(())
}
