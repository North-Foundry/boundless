//! Independently controlled actuation coordinates.

use crate::identity::ActuatorId;

/// One named actuator coordinate vector with a fixed positive dimension.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Actuator {
    id: ActuatorId,
    name: String,
    dimension: usize,
}

impl Actuator {
    /**
     * Create an actuator owned by one model identity.
     */
    pub(crate) fn new(id: ActuatorId, name: String, dimension: usize) -> Self {
        Self {
            id,
            name,
            dimension,
        }
    }

    /**
     * Return the actuator identity.
     */
    pub const fn id(&self) -> ActuatorId {
        self.id
    }

    /**
     * Return the human-readable actuator name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }

    /**
     * Return the actuator coordinate dimension.
     */
    pub const fn dimension(&self) -> usize {
        self.dimension
    }
}
