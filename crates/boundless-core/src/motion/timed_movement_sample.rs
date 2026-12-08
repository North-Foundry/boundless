use boundless_math::Scalar;

use crate::{CommandedVelocity, Position, ProfileSample};

/// A coherent timed movement observation from one temporal profile evaluation.
#[derive(Clone, Debug, PartialEq)]
pub struct TimedMovementSample {
    position: Position,
    profile_sample: ProfileSample,
    commanded_velocity: Option<CommandedVelocity>,
}

impl TimedMovementSample {
    /**
     * Assemble a position, temporal sample, and optional affine velocity.
     */
    pub(crate) fn new(
        position: Position,
        profile_sample: ProfileSample,
        commanded_velocity: Option<CommandedVelocity>,
    ) -> Self {
        Self {
            position,
            profile_sample,
            commanded_velocity,
        }
    }

    /**
     * Borrow the sampled absolute position.
     */
    pub fn position(&self) -> &Position {
        &self.position
    }

    /**
     * Borrow the temporal profile sample used to produce the position.
     */
    pub fn profile_sample(&self) -> &ProfileSample {
        &self.profile_sample
    }

    /**
     * Return normalized progress from the same profile evaluation.
     */
    pub fn progress(&self) -> Scalar {
        self.profile_sample.progress()
    }

    /**
     * Borrow commanded affine velocities when available for this sample.
     */
    pub fn commanded_velocity(&self) -> Option<&CommandedVelocity> {
        self.commanded_velocity.as_ref()
    }

    /**
     * Consume the sample and transfer ownership without cloning.
     */
    pub fn into_parts(self) -> (Position, ProfileSample, Option<CommandedVelocity>) {
        (self.position, self.profile_sample, self.commanded_velocity)
    }
}
