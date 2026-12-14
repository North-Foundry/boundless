use std::{hint::black_box, time::Duration};

use boundless_sdk::prelude::*;
use boundless_standard::ForwardBackwardLookAhead;

use super::heap;

pub(super) const TICK: Duration = Duration::from_millis(1);
pub(super) const CAPACITIES: ExecutionCapacities = ExecutionCapacities {
    events: 9,
    proposals: 1,
    retirements: 4,
    transitions: 4,
    velocity: true,
};

pub(super) struct Machine {
    pub(super) axes: AxisSpace,
    planner: MotionPlanner,
    limits: AxisKinematicLimits,
}

impl Machine {
    /**
     * Build the test axis and limits, optionally enabling finite jerk.
     */
    pub(super) fn new(jerk: Option<Scalar>) -> Self {
        let axes = AxisSpace::builder().linear("X").build().unwrap();
        let mut limit = AxisKinematicLimit::default()
            .with_velocity(8.0)
            .unwrap()
            .with_acceleration(16.0)
            .unwrap()
            .with_deceleration(12.0)
            .unwrap();
        if let Some(jerk) = jerk {
            limit = limit.with_jerk(jerk).unwrap();
        }
        Self {
            limits: AxisKinematicLimits::builder(axes.clone())
                .axis("X", limit)
                .build()
                .unwrap(),
            planner: MotionPlanner::new(),
            axes,
        }
    }

    /**
     * Make a connected affine block at the common test feed.
     */
    pub(super) fn block(&self, start: Scalar, end: Scalar) -> MotionBlock {
        MotionBlock::new(
            LinearPath::new(
                self.axes.position([start]).unwrap(),
                self.axes.position([end]).unwrap(),
            )
            .unwrap(),
            FeedRate::millimeters_per_second(4.0).unwrap(),
        )
    }

    /**
     * Start with an unqueued executor at the stream origin.
     */
    pub(super) fn executor(&self) -> MotionExecutor<'static> {
        MotionExecutor::new(self.axes.position([0.0]).unwrap()).unwrap()
    }

    /**
     * Use forward/backward planning and leave certification disabled.
     */
    pub(super) fn stream<'a>(
        &'a self,
        executor: MotionExecutor<'a>,
        law: &'a dyn MotionLaw,
        policy: &'a dyn StreamingPolicy,
        capacity: usize,
        execution: ExecutionCapacities,
    ) -> StreamingPlanner<'a> {
        StreamingPlanner::new(
            executor,
            &self.planner,
            &self.limits,
            law,
            &ForwardBackwardLookAhead,
            policy,
            StreamingConfig {
                capacity,
                execution,
                certification: false,
            },
        )
        .unwrap()
    }
}

/**
 * Count heap traffic during interpolation and borrowed observation.
 */
pub(super) fn tick<'a>(stream: &'a mut StreamingPlanner<'_>, budget: Duration) -> PreparedStep<'a> {
    let step = heap::assert_heap_free(|| {
        let step = stream.tick_prepared(budget).unwrap();
        black_box(step.commanded_position().as_slice());
        black_box(
            step.commanded_velocity()
                .map(|value| value.axis_velocities()),
        );
        black_box(step.active_primitive_name());
        black_box(step.fault());
        for (index, event) in step.events().iter().enumerate() {
            black_box(event);
            black_box(step.completion_position(index));
        }
        step
    });
    assert_eq!(step.consumed_time() + step.remaining_time(), budget);
    step
}

/**
 * Read the realized axis velocity from the published executable profile.
 */
pub(super) fn velocity(movement: &TimedMovement, elapsed: Duration) -> Scalar {
    movement
        .sample_at(elapsed)
        .unwrap()
        .commanded_velocity()
        .unwrap()
        .axis_velocities()[0]
        .unwrap()
}
