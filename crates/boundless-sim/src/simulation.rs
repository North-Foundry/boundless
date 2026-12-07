use std::time::Duration;

use boundless_core::{MotionPlanner, MotionTiming, Position, TimedMovement};
use boundless_math::Scalar;

use crate::trace::{Trace, TraceMetadata, TraceSample};
use crate::virtual_clock::VirtualClock;
use crate::{SimulationBuilder, SimulationError};

const MAX_TRACE_SAMPLES: usize = 1_000_000;
const MAX_TRACE_COORDINATES: usize = 8_000_000;

struct ScheduledMovement {
    end_time_ns: u64,
    movement: TimedMovement,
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
        let end_time_ns = self
            .duration_ns()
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
            end_time_ns,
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
        let mut samples = Vec::with_capacity(self.sample_count);
        samples.push(TraceSample::new(
            0,
            0,
            None,
            self.initial_position.as_slice(),
        ));
        let mut position_buffer = vec![0.0; self.initial_position.axis_space().dimension()];
        let mut start_time_ns = 0;
        for (movement_index, scheduled) in self.movements.iter().enumerate() {
            let boundary = scheduled.end_time_ns;
            while let Some(tick) = clock.take_tick_before(boundary) {
                record_sample(
                    scheduled,
                    start_time_ns,
                    tick,
                    movement_index,
                    &mut position_buffer,
                    &mut samples,
                )?;
            }
            record_sample(
                scheduled,
                start_time_ns,
                boundary,
                movement_index,
                &mut position_buffer,
                &mut samples,
            )?;
            clock.pass_boundary(boundary);
            start_time_ns = boundary;
        }
        let metadata = TraceMetadata::new(
            self.initial_position.axis_space().clone(),
            self.cycle_time_ns,
            self.duration_ns(),
            samples.len(),
            self.movements.len(),
        );
        Ok(Trace::new(metadata, samples))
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
 * Evaluate the production temporal interpolator and retain the sampled values.
 */
fn record_sample(
    scheduled: &ScheduledMovement,
    start_time_ns: u64,
    time_ns: u64,
    movement_index: usize,
    output: &mut [Scalar],
    samples: &mut Vec<TraceSample>,
) -> Result<(), SimulationError> {
    let elapsed = Duration::from_nanos(time_ns - start_time_ns);
    scheduled.movement.sample(elapsed, output)?;
    samples.push(TraceSample::new(
        samples.len(),
        time_ns,
        Some(movement_index),
        output,
    ));
    Ok(())
}
