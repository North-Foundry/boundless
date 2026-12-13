use std::{hint::black_box, time::Duration};

use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, ForwardBackwardLookAhead, TimedMovementPrimitive,
    TrapezoidalProfileGenerator,
};

/**
 * Reserve one retirement slot per permitted transition.
 */
pub(super) fn capacities(
    events: usize,
    proposals: usize,
    transitions: usize,
    velocity: bool,
) -> ExecutionCapacities {
    ExecutionCapacities {
        events,
        proposals,
        retirements: transitions,
        transitions,
        velocity,
    }
}

/**
 * Build a coordinated move whose axes have distinct positive displacements.
 */
pub(super) fn linear_movement(
    dimensions: usize,
    duration: Duration,
    profile: impl MotionProfile + 'static,
) -> TimedMovement {
    assert_eq!(profile.duration(), duration);
    let axes = (0..dimensions)
        .fold(AxisSpace::builder(), |builder, index| {
            builder.linear(format!("A{index}"))
        })
        .build()
        .unwrap();
    let start = axes.position(vec![0.0; dimensions]).unwrap();
    let target = axes
        .position(
            (0..dimensions)
                .map(|index| (index + 1) as Scalar)
                .collect::<Vec<_>>(),
        )
        .unwrap();
    TimedMovement::with_profile(LinearPath::new(start, target).unwrap(), profile).unwrap()
}

/**
 * Prepare a protected plan before entering the counted region.
 */
pub(super) fn prepare_executor<'plan>(
    axes: &AxisSpace,
    plan: &'plan MotionPlan,
    capacities: ExecutionCapacities,
) -> MotionExecutor<'plan> {
    let mut executor = MotionExecutor::new(axes.position([0.0, 0.0]).unwrap()).unwrap();
    TimedMovementPrimitive::enqueue_plan(&mut executor, plan).unwrap();
    executor.prepare(capacities).unwrap();
    executor.start().unwrap();
    executor
}

/**
 * Produce an actual planned line, fillet and exit line.
 */
pub(super) fn planned_blend() -> (AxisSpace, MotionPlan) {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let points = [[0.0, 0.0], [100.0, 0.0], [100.0, 100.0]];
    let blocks = points
        .windows(2)
        .map(|pair| {
            let path = LinearPath::new(
                axes.position(pair[0]).unwrap(),
                axes.position(pair[1]).unwrap(),
            )
            .unwrap();
            MotionBlock::new(path, FeedRate::millimeters_per_second(40.0).unwrap())
                .with_path_control(PathControl::Blend {
                    tolerance: PathTolerance::new(0.1).unwrap(),
                })
        })
        .collect::<Vec<_>>();
    let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy).unwrap();
    let limit = AxisKinematicLimit::default()
        .with_velocity(40.0)
        .unwrap()
        .with_acceleration(200.0)
        .unwrap()
        .with_deceleration(200.0)
        .unwrap();
    let limits = AxisKinematicLimits::new(axes.clone(), [limit, limit]).unwrap();
    let plan = MotionPlanner::new()
        .plan_geometry(
            &geometry,
            &limits,
            &TrapezoidalProfileGenerator,
            &ForwardBackwardLookAhead,
        )
        .unwrap();
    (axes, plan)
}

/**
 * Include every borrowed step observation in the measured region.
 */
pub(super) fn sample_and_observe(
    executor: &mut MotionExecutor<'_>,
    budget: Duration,
) -> PreparedOutcome {
    let step = executor.tick_prepared(budget).unwrap();
    black_box(step.commanded_position().as_slice());
    black_box(
        step.commanded_velocity()
            .map(|velocity| velocity.axis_velocities()),
    );
    black_box(step.primitive_progress());
    black_box(step.active_primitive());
    black_box(step.active_primitive_name());
    black_box(step.primitive_elapsed_time());
    black_box(step.pending_count());
    black_box(step.state());
    black_box(step.execution_time());
    black_box(step.consumed_time());
    black_box(step.remaining_time());
    black_box(step.fault());
    for (index, event) in step.events().iter().copied().enumerate() {
        black_box(event);
        if let Some(position) = step.completion_position(index) {
            black_box(position.as_slice());
        }
    }
    step.outcome()
}
