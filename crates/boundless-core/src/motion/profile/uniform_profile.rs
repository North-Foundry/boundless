use std::time::Duration;

use boundless_math::Scalar;

use super::{MotionProfile, ProfileError, ProfileSample};
use crate::motion::progress::elapsed_progress;

/// Internal compatibility profile for legacy uniform timed movements.
///
/// This type is deliberately not public. Core cannot depend on the standard
/// crate, and the standard constant-velocity profile is the public
/// implementation.
pub(crate) struct UniformProfile {
    duration: Duration,
}

impl UniformProfile {
    /**
     * Require a positive duration for uniform progression.
     */
    pub(crate) fn new(duration: Duration) -> Result<Self, ProfileError> {
        if duration.is_zero() {
            return Err(ProfileError::ZeroDuration);
        }
        Ok(Self { duration })
    }

    /**
     * Return the reciprocal duration used as the uniform normalized velocity.
     */
    fn velocity(&self) -> Scalar {
        self.duration.as_secs_f64().recip()
    }
}

impl MotionProfile for UniformProfile {
    /**
     * Return the stored positive duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Map elapsed time to the exact endpoints or precise interior progress.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let progress = if elapsed.is_zero() {
            0.0
        } else if elapsed == self.duration {
            1.0
        } else {
            elapsed_progress(elapsed, self.duration)
        };
        Ok(ProfileSample::new(
            progress,
            Some(self.velocity()),
            Some(0.0),
            Some(0.0),
        ))
    }

    /**
     * Declare the affine progress law used by legacy timed movements.
     */
    fn has_uniform_progress(&self) -> bool {
        true
    }
}
