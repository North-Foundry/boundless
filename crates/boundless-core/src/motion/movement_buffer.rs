use boundless_math::Scalar;

use crate::{AxisError, AxisSpace, CommandedVelocity, Position};

/// Reusable position and velocity storage for timed movement sampling.
pub struct MovementBuffer {
    position: Position,
    coordinates: Vec<Scalar>,
    commanded_velocity: CommandedVelocity,
    velocity_available: bool,
}

impl MovementBuffer {
    /**
     * Allocate reusable storage for one ordered axis space.
     */
    pub fn new(axis_space: &AxisSpace) -> Result<Self, AxisError> {
        let dimension = axis_space.dimension();
        Ok(Self {
            position: axis_space.position(vec![0.0; dimension])?,
            coordinates: vec![0.0; dimension],
            commanded_velocity: CommandedVelocity::reusable(dimension),
            velocity_available: false,
        })
    }

    /**
     * Borrow the most recently sampled position after a successful operation.
     */
    pub fn position(&self) -> &Position {
        &self.position
    }

    /**
     * Borrow the most recently sampled commanded velocity when requested and available.
     */
    pub fn commanded_velocity(&self) -> Option<&CommandedVelocity> {
        self.velocity_available.then_some(&self.commanded_velocity)
    }

    /**
     * Release any retained custom path unit outside the sampling cycle.
     * Call before replacing a movement whose unit could lose its last owner.
     * Axis storage and the last valid position remain available.
     */
    pub fn clear_velocity(&mut self) {
        self.velocity_available = false;
        self.commanded_velocity.set_path_value(None, None);
    }

    /**
     * Borrow the reusable geometry scratch slice.
     */
    pub(crate) fn coordinates_mut(&mut self) -> &mut [Scalar] {
        &mut self.coordinates
    }

    /**
     * Validate and commit sampled coordinates into the retained position.
     */
    pub(crate) fn commit_coordinates(&mut self) -> Result<(), AxisError> {
        self.position.copy_coordinates_from_slice(&self.coordinates)
    }

    /**
     * Copy an already validated endpoint into the reusable position storage.
     */
    pub(crate) fn commit_position(&mut self, position: &Position) {
        debug_assert!(
            self.position
                .axis_space()
                .is_compatible(position.axis_space())
        );
        self.position.copy_coordinates_from(position);
    }

    /**
     * Borrow reusable velocity storage for a movement with matching dimensions.
     */
    pub(crate) fn commanded_velocity_mut(&mut self) -> &mut CommandedVelocity {
        &mut self.commanded_velocity
    }

    /**
     * Mark whether this sample contains an available requested velocity.
     */
    pub(crate) fn set_velocity_available(&mut self, available: bool) {
        self.velocity_available = available;
    }

    /**
     * Check that the retained position belongs to the movement axis space.
     */
    pub(crate) fn is_compatible(&self, axis_space: &AxisSpace) -> bool {
        self.position.axis_space().is_compatible(axis_space)
    }
}
