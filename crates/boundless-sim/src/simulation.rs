use std::{sync::Arc, time::Duration};

use boundless_core::{
    CommandedVelocity, ExecutionError, ExecutionEvent, MotionError, MotionExecutor, MotionPlanner,
    MotionTiming, Position, TimedMovement,
};
use boundless_math::Scalar;
use boundless_standard::TimedMovementPrimitive;

use crate::trace::{Trace, TraceMetadata, TraceMovement, TraceSample};
use crate::virtual_clock::VirtualClock;
use crate::{SimulationBuilder, SimulationError};

const MAX_TRACE_SAMPLES: usize = 1_000_000;
// Every movement contributes an endpoint sample, so this cap also bounds
// the number of axis velocity components shared by the trace.
const MAX_TRACE_COORDINATES: usize = 8_000_000;

struct ScheduledMovement {
    start_time_ns: u64,
    end_time_ns: u64,
    movement: TimedMovement,
    commanded_velocity: Option<Arc<CommandedVelocity>>,
}

/// An ordered movement sequence executed using deterministic virtual time.
pub struct Simulation {
    initial_position: Position,
    cycle_time_ns: u64,
    movements: Vec<ScheduledMovement>,
    off_grid_boundaries: usize,
    sample_count: usize,
}

impl Simulation {
    /**
     * Begin configuring a simulation using a default 1 ms cycle time.
     */
    pub fn builder() -> SimulationBuilder {
        SimulationBuilder::default()
    }

    /**
     * Initialize a validated simulation and bound even the initial sample size.
     */
    pub(crate) fn new(
        initial_position: Position,
        cycle_time_ns: u64,
    ) -> Result<Self, SimulationError> {
        if initial_position.axis_space().dimension() > MAX_TRACE_COORDINATES {
            return Err(SimulationError::TraceLimit { maximum_samples: 0 });
        }
        Ok(Self {
            initial_position,
            cycle_time_ns,
            movements: Vec::new(),
            off_grid_boundaries: 0,
            sample_count: 1,
        })
    }

    /**
     * Append an absolute linear target with a duration or requested feed.
     * Start at the last scheduled endpoint and leave the plan intact on error.
     */
    pub fn move_linear(
        &mut self,
        target: impl Into<Vec<Scalar>>,
        timing: impl Into<MotionTiming>,
    ) -> Result<(), SimulationError> {
        let start = self.current_target();
        let target = start.axis_space().position(target)?;
        let movement = MotionPlanner::default().plan_linear(start.clone(), target, timing)?;
        self.append(movement)
    }

    /**
     * Append a built-in or external timed path if it is positionally continuous.
     * Reject overflow or resource limits before modifying the movement sequence.
     */
    pub fn append(&mut self, movement: TimedMovement) -> Result<(), SimulationError> {
        let current_target = self.current_target();
        let axis_space = current_target.axis_space();
        if !axis_space.is_compatible(movement.axis_space()) {
            return Err(SimulationError::IncompatibleAxisSpace);
        }
        if current_target.as_slice() != movement.start().as_slice() {
            return Err(SimulationError::DiscontinuousMovement);
        }

        let duration_ns = u64::try_from(movement.duration().as_nanos())
            .map_err(|_| SimulationError::TimestampOverflow)?;
        let start_time_ns = self.duration_ns();
        let end_time_ns = start_time_ns
            .checked_add(duration_ns)
            .ok_or(SimulationError::TimestampOverflow)?;
        let off_grid =
            self.off_grid_boundaries + usize::from(!end_time_ns.is_multiple_of(self.cycle_time_ns));
        let sample_count = 1 + u128::from(end_time_ns / self.cycle_time_ns) + off_grid as u128;
        let maximum_samples = MAX_TRACE_SAMPLES.min(MAX_TRACE_COORDINATES / axis_space.dimension());
        if sample_count > maximum_samples as u128 {
            return Err(SimulationError::TraceLimit { maximum_samples });
        }

        self.movements.push(ScheduledMovement {
            start_time_ns,
            end_time_ns,
            commanded_velocity: movement.commanded_velocity().cloned().map(Arc::new),
            movement,
        });
        self.off_grid_boundaries = off_grid;
        self.sample_count = sample_count as usize;
        Ok(())
    }

    /**
     * Execute the sequence from time zero and return an ordered commanded trace.
     */
    pub fn run(&self) -> Result<Trace, SimulationError> {
        let mut clock = VirtualClock::new(self.cycle_time_ns);
        let mut executor = MotionExecutor::new(self.initial_position.clone())
            .map_err(simulation_execution_error)?;
        for scheduled in &self.movements {
            executor
                .enqueue(TimedMovementPrimitive::borrowed(&scheduled.movement))
                .map_err(simulation_execution_error)?;
        }
        executor.start().map_err(simulation_execution_error)?;
        let mut samples = Vec::with_capacity(self.sample_count);
        samples.push(TraceSample::new(
            0,
            0,
            None,
            self.initial_position.as_slice(),
            None,
        ));
        let mut sample_time_ns = 0;
        let mut movement_index = 0;
        let duration_ns = self.duration_ns();
        while sample_time_ns < duration_ns {
            let time_ns = clock.take_tick_before(duration_ns).unwrap_or(duration_ns);
            let budget = Duration::from_nanos(time_ns - sample_time_ns);
            let step = executor.tick(budget).map_err(simulation_execution_error)?;
            if step.consumed_time() != budget {
                return Err(SimulationError::Execution(
                    "executor stopped before the scheduled sample time".to_owned(),
                ));
            }

            let mut observed_boundary_at_tick = false;
            for event in step.events() {
                if let ExecutionEvent::PrimitiveCompleted {
                    execution_time,
                    position,
                    ..
                } = event
                {
                    let boundary = u64::try_from(execution_time.as_nanos())
                        .map_err(|_| SimulationError::TimestampOverflow)?;
                    let scheduled = self.scheduled_movement(movement_index)?;
                    if boundary != scheduled.end_time_ns {
                        return Err(SimulationError::Execution(
                            "timed movement completed at an unexpected boundary".to_owned(),
                        ));
                    }
                    samples.push(TraceSample::new(
                        samples.len(),
                        boundary,
                        Some(movement_index),
                        position.as_slice(),
                        None,
                    ));
                    movement_index += 1;
                    observed_boundary_at_tick = boundary == time_ns;
                }
            }

            if !observed_boundary_at_tick {
                let scheduled = self.scheduled_movement(movement_index)?;
                samples.push(TraceSample::new(
                    samples.len(),
                    time_ns,
                    Some(movement_index),
                    step.snapshot().commanded_position().as_slice(),
                    scheduled.commanded_velocity.clone(),
                ));
            }
            sample_time_ns = time_ns;
        }
        let movements = self
            .movements
            .iter()
            .map(|scheduled| {
                TraceMovement::new(
                    scheduled.start_time_ns,
                    scheduled.end_time_ns,
                    &scheduled.movement,
                )
            })
            .collect();
        let metadata = TraceMetadata::new(
            self.initial_position.axis_space().clone(),
            self.cycle_time_ns,
            duration_ns,
            samples.len(),
            movements,
        );
        Ok(Trace::new(metadata, samples))
    }

    /**
     * Borrow the next scheduled movement while associating executor events with Trace v2 metadata.
     */
    fn scheduled_movement(&self, index: usize) -> Result<&ScheduledMovement, SimulationError> {
        self.movements.get(index).ok_or_else(|| {
            SimulationError::Execution(
                "executor observations exceeded the scheduled moves".to_owned(),
            )
        })
    }

    /**
     * Borrow the initial position or most recently scheduled absolute endpoint.
     */
    fn current_target(&self) -> &Position {
        self.movements
            .last()
            .map_or(&self.initial_position, |scheduled| {
                scheduled.movement.target()
            })
    }

    /**
     * Return the last checked integer boundary, or zero for an empty sequence.
     */
    fn duration_ns(&self) -> u64 {
        self.movements
            .last()
            .map_or(0, |scheduled| scheduled.end_time_ns)
    }
}

/**
 * Recover a typed motion failure from the executor's structured fault cause.
 */
fn simulation_execution_error(error: ExecutionError) -> SimulationError {
    if let Some(motion_error) = error
        .fault()
        .and_then(|fault| fault.cause())
        .and_then(|cause| cause.downcast_ref::<MotionError>())
    {
        SimulationError::Motion(motion_error.clone())
    } else {
        SimulationError::Execution(error.to_string())
    }
}
