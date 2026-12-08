use boundless_math::Scalar;

use super::{ProfileDerivative, ProfileError};

/// Normalized path progression and its available temporal derivatives.
///
/// An absent derivative means unavailable or mathematically undefined. It is
/// never interpreted as zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfileSample {
    progress: Scalar,
    velocity: Option<Scalar>,
    acceleration: Option<Scalar>,
    jerk: Option<Scalar>,
}

impl ProfileSample {
    /**
     * Assemble a sample. Validation is deferred to the public sample validator.
     * An absent derivative means unavailable or mathematically undefined.
     */
    pub fn new(
        progress: Scalar,
        velocity: Option<Scalar>,
        acceleration: Option<Scalar>,
        jerk: Option<Scalar>,
    ) -> Self {
        Self {
            progress,
            velocity,
            acceleration,
            jerk,
        }
    }

    /**
     * Return the normalized path parameter in [0, 1].
     */
    pub fn progress(&self) -> Scalar {
        self.progress
    }

    /**
     * Return the first temporal derivative of progress, in reciprocal seconds.
     * A valid finite forward profile reports a nonnegative value when present.
     */
    pub fn velocity(&self) -> Option<Scalar> {
        self.velocity
    }

    /**
     * Return the second temporal derivative of progress, in reciprocal seconds squared.
     */
    pub fn acceleration(&self) -> Option<Scalar> {
        self.acceleration
    }

    /**
     * Return the third temporal derivative of progress, in reciprocal seconds cubed.
     */
    pub fn jerk(&self) -> Option<Scalar> {
        self.jerk
    }
}

/**
 * Reject non-finite progress, progress outside [0, 1], non-finite derivatives,
 * and negative normalized velocity. An absent derivative is valid and never
 * treated as zero.
 */
pub fn validate_profile_sample(sample: &ProfileSample) -> Result<(), ProfileError> {
    if !sample.progress.is_finite() {
        return Err(ProfileError::NonFiniteProgress(sample.progress));
    }
    if !(0.0..=1.0).contains(&sample.progress) {
        return Err(ProfileError::ProgressOutOfRange(sample.progress));
    }
    for (derivative, value) in [
        (ProfileDerivative::Velocity, sample.velocity),
        (ProfileDerivative::Acceleration, sample.acceleration),
        (ProfileDerivative::Jerk, sample.jerk),
    ] {
        if value.is_some_and(|value| !value.is_finite()) {
            return Err(ProfileError::NonFiniteDerivative(derivative));
        }
    }
    if let Some(velocity) = sample.velocity
        && velocity < 0.0
    {
        return Err(ProfileError::NegativeVelocity(velocity));
    }
    Ok(())
}
