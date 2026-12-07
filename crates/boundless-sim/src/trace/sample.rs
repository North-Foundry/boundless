use std::sync::Arc;

use boundless_core::CommandedVelocity;
use boundless_math::Scalar;

/// A commanded position and its location in the virtual execution sequence.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceSample {
    index: usize,
    time_ns: u64,
    movement_index: Option<usize>,
    coordinates: Box<[Scalar]>,
    commanded_velocity: Option<Arc<CommandedVelocity>>,
}

impl TraceSample {
    /**
     * Copy the sample buffer in configured axis order.
     */
    pub(crate) fn new(
        index: usize,
        time_ns: u64,
        movement_index: Option<usize>,
        coordinates: &[Scalar],
        commanded_velocity: Option<Arc<CommandedVelocity>>,
    ) -> Self {
        Self {
            index,
            time_ns,
            movement_index,
            coordinates: coordinates.into(),
            commanded_velocity,
        }
    }

    /**
     * Return the zero-based sample index.
     */
    pub fn index(&self) -> usize {
        self.index
    }

    /**
     * Return the absolute virtual timestamp in integer nanoseconds.
     */
    pub fn time_ns(&self) -> u64 {
        self.time_ns
    }

    /**
     * Return the zero-based movement index, absent at initial time zero.
     * An endpoint belongs to the movement that just completed.
     */
    pub fn movement_index(&self) -> Option<usize> {
        self.movement_index
    }

    /**
     * Borrow the commanded coordinates in axis-definition order.
     */
    pub fn coordinates(&self) -> &[Scalar] {
        &self.coordinates
    }

    /**
     * Borrow analytical commanded velocities when defined for this sample.
     */
    pub fn commanded_velocity(&self) -> Option<&CommandedVelocity> {
        self.commanded_velocity.as_deref()
    }
}
