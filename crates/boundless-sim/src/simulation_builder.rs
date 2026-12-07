use std::time::Duration;

use boundless_core::AxisSpace;
use boundless_math::Scalar;

use crate::{Simulation, SimulationError};

/// Configuration for an absolute starting position and virtual cycle.
pub struct SimulationBuilder {
    axis_space: Option<AxisSpace>,
    initial_coordinates: Option<Vec<Scalar>>,
    cycle_time: Duration,
}

impl Default for SimulationBuilder {
    /**
     * Set a one-millisecond default cycle. The caller supplies space and position.
     */
    fn default() -> Self {
        Self {
            axis_space: None,
            initial_coordinates: None,
            cycle_time: Duration::from_millis(1),
        }
    }
}

impl SimulationBuilder {
    /**
     * Supply the immutable coordinate definitions for the simulation.
     */
    pub fn axis_space(mut self, axis_space: AxisSpace) -> Self {
        self.axis_space = Some(axis_space);
        self
    }

    /**
     * Supply the commanded coordinates at virtual time zero in axis order.
     */
    pub fn initial_position(mut self, coordinates: impl Into<Vec<Scalar>>) -> Self {
        self.initial_coordinates = Some(coordinates.into());
        self
    }

    /**
     * Configure the interval between ticks on the global virtual grid.
     */
    pub fn cycle_time(mut self, cycle_time: Duration) -> Self {
        self.cycle_time = cycle_time;
        self
    }

    /**
     * Validate the coordinate configuration and positive integer cycle size.
     */
    pub fn build(self) -> Result<Simulation, SimulationError> {
        if self.cycle_time.is_zero() {
            return Err(SimulationError::ZeroCycleTime);
        }
        let cycle_time_ns = u64::try_from(self.cycle_time.as_nanos())
            .map_err(|_| SimulationError::TimestampOverflow)?;
        let axis_space = self.axis_space.ok_or(SimulationError::MissingAxisSpace)?;
        let coordinates = self
            .initial_coordinates
            .ok_or(SimulationError::MissingInitialPosition)?;
        Simulation::new(axis_space.position(coordinates)?, cycle_time_ns)
    }
}
