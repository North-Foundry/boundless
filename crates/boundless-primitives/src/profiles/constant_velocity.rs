use std::time::Duration;

use boundless_sdk::*;

/// Uniform normalized progression over a fixed positive duration.
///
/// The interior velocity is constant. Transitions between rest and that
/// velocity are instantaneous, so this profile is not acceleration-limited
/// and not jerk-limited.
pub struct ConstantVelocityProfile {
    duration: Duration,
}

impl ConstantVelocityProfile {
    /**
     * Require a strictly positive duration.
     */
    pub fn new(duration: Duration) -> Result<Self, ProfileError> {
        if duration.is_zero() {
            return Err(ProfileError::ZeroDuration);
        }
        Ok(Self { duration })
    }

    /**
     * Return the reciprocal duration as normalized progress velocity.
     */
    fn velocity(&self) -> Scalar {
        self.duration.as_secs_f64().recip()
    }
}

impl MotionProfile for ConstantVelocityProfile {
    /**
     * Return the configured positive duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Return exact endpoint progress and uniform interior progression.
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
            let progress = elapsed.as_secs_f64() / self.duration.as_secs_f64();
            if progress < 1.0 {
                progress
            } else {
                Scalar::next_down(1.0)
            }
        };
        Ok(ProfileSample::new(
            progress,
            Some(self.velocity()),
            Some(0.0),
            Some(0.0),
        ))
    }

    /**
     * Declare uniform normalized progression.
     */
    fn has_uniform_progress(&self) -> bool {
        true
    }
}
