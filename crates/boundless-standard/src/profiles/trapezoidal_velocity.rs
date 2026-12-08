use std::time::Duration;

use boundless_sdk::*;

const NANOS_PER_SECOND: Scalar = 1_000_000_000.0;

/// A finite forward normalized movement with trapezoidal or triangular velocity.
///
/// The profile starts and ends at rest, accelerates at one configured rate,
/// optionally cruises, and decelerates at a separately configured rate.
/// Acceleration is discontinuous at phase transitions, so jerk is undefined
/// there and this profile is not jerk-limited.
pub struct TrapezoidalVelocityProfile {
    total_duration: Duration,
    total_seconds: Scalar,
    acceleration_time: Scalar,
    cruise_time: Scalar,
    deceleration_time: Scalar,
    acceleration: Scalar,
    deceleration: Scalar,
    cruise_velocity: Scalar,
    acceleration_distance: Scalar,
    deceleration_distance: Scalar,
    cruise_distance: Scalar,
}

impl TrapezoidalVelocityProfile {
    /**
     * Precompute phase boundaries for a unit normalized movement.
     */
    pub fn new(
        max_velocity: Scalar,
        max_acceleration: Scalar,
        max_deceleration: Scalar,
    ) -> Result<Self, ProfileError> {
        for (parameter, value) in [
            ("max_velocity", max_velocity),
            ("max_acceleration", max_acceleration),
            ("max_deceleration", max_deceleration),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(ProfileError::InvalidParameter { parameter, value });
            }
        }

        let lower_limit = max_acceleration.min(max_deceleration);
        let upper_limit = max_acceleration.max(max_deceleration);
        let ratio = lower_limit / upper_limit;
        let triangular_velocity = lower_limit.sqrt() * (2.0 / (1.0 + ratio)).sqrt();
        if !triangular_velocity.is_finite() || triangular_velocity <= 0.0 {
            return Err(ProfileError::NumericalFailure {
                operation: "triangular peak velocity",
            });
        }

        let (
            velocity,
            acceleration_time,
            cruise_time,
            deceleration_time,
            acceleration_distance,
            deceleration_distance,
            cruise_distance,
        ) = if max_velocity >= triangular_velocity {
            let velocity = triangular_velocity;
            let acceleration_time = velocity / max_acceleration;
            let deceleration_time = velocity / max_deceleration;
            (
                velocity,
                acceleration_time,
                0.0,
                deceleration_time,
                0.5 * velocity * acceleration_time,
                0.5 * velocity * deceleration_time,
                0.0,
            )
        } else {
            let velocity = max_velocity;
            let acceleration_time = velocity / max_acceleration;
            let deceleration_time = velocity / max_deceleration;
            let acceleration_distance = 0.5 * velocity * acceleration_time;
            let deceleration_distance = 0.5 * velocity * deceleration_time;
            let mut cruise_distance = 1.0 - acceleration_distance - deceleration_distance;
            if !cruise_distance.is_finite() {
                return Err(ProfileError::NumericalFailure {
                    operation: "cruise distance",
                });
            }
            if cruise_distance < 0.0 {
                let tolerance = Tolerance::new(16.0 * Scalar::EPSILON, 0.0).map_err(|_| {
                    ProfileError::NumericalFailure {
                        operation: "cruise distance tolerance",
                    }
                })?;
                if tolerance.matches(cruise_distance, 0.0) {
                    cruise_distance = 0.0;
                } else {
                    return Err(ProfileError::InfeasibleProfile {
                        reason: "accelerating and decelerating distances exceed the unit movement",
                    });
                }
            }
            if cruise_distance > 1.0 {
                return Err(ProfileError::NumericalFailure {
                    operation: "cruise distance",
                });
            }
            (
                velocity,
                acceleration_time,
                cruise_distance / velocity,
                deceleration_time,
                acceleration_distance,
                deceleration_distance,
                cruise_distance,
            )
        };
        if !acceleration_time.is_finite() || acceleration_time <= 0.0 {
            return Err(ProfileError::NumericalFailure {
                operation: "acceleration duration",
            });
        }
        if !deceleration_time.is_finite() || deceleration_time <= 0.0 {
            return Err(ProfileError::NumericalFailure {
                operation: "deceleration duration",
            });
        }
        if !cruise_time.is_finite() || cruise_time < 0.0 {
            return Err(ProfileError::NumericalFailure {
                operation: "cruise duration",
            });
        }
        let total_seconds = acceleration_time + cruise_time + deceleration_time;
        if !total_seconds.is_finite() || total_seconds <= 0.0 {
            return Err(ProfileError::NumericalFailure {
                operation: "total duration",
            });
        }
        let total_duration = represent_duration(total_seconds)?;

        Ok(Self {
            total_duration,
            total_seconds,
            acceleration_time,
            cruise_time,
            deceleration_time,
            acceleration: max_acceleration,
            deceleration: max_deceleration,
            cruise_velocity: velocity,
            acceleration_distance,
            deceleration_distance,
            cruise_distance,
        })
    }
}

impl MotionProfile for TrapezoidalVelocityProfile {
    /**
     * Return the represented duration, rounded upward to whole nanoseconds.
     */
    fn duration(&self) -> Duration {
        self.total_duration
    }

    /**
     * Evaluate the precomputed acceleration, cruise, or deceleration phase.
     *
     * At phase boundaries acceleration uses the following phase's value and
     * jerk is unavailable. At exact endpoints acceleration uses the interior
     * one-sided value and jerk is unavailable.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.total_duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.total_duration,
            });
        }
        if elapsed.is_zero() {
            return Ok(ProfileSample::new(
                0.0,
                Some(0.0),
                Some(self.acceleration),
                None,
            ));
        }
        if elapsed == self.total_duration {
            return Ok(ProfileSample::new(
                1.0,
                Some(0.0),
                Some(-self.deceleration),
                None,
            ));
        }

        let time = elapsed.as_secs_f64();
        let cruise_end = self.acceleration_time + self.cruise_time;
        if time == self.acceleration_time {
            return Ok(ProfileSample::new(
                self.acceleration_distance,
                Some(self.cruise_velocity),
                Some(if self.cruise_time > 0.0 {
                    0.0
                } else {
                    -self.deceleration
                }),
                None,
            ));
        }
        if self.cruise_time > 0.0 && time == cruise_end {
            return Ok(ProfileSample::new(
                1.0 - self.deceleration_distance,
                Some(self.cruise_velocity),
                Some(-self.deceleration),
                None,
            ));
        }

        let sample = if time < self.acceleration_time {
            let progress = 0.5 * self.acceleration * time * time;
            ProfileSample::new(
                progress,
                Some(self.acceleration * time),
                Some(self.acceleration),
                Some(0.0),
            )
        } else if time < cruise_end {
            let local = time - self.acceleration_time;
            let progress = self.acceleration_distance + self.cruise_velocity * local;
            ProfileSample::new(progress, Some(self.cruise_velocity), Some(0.0), Some(0.0))
        } else {
            let remaining = (self.total_seconds - time).max(0.0);
            let progress = (1.0 - 0.5 * self.deceleration * remaining * remaining).min(1.0);
            let progress = if progress < 1.0 {
                progress
            } else {
                Scalar::next_down(1.0)
            };
            ProfileSample::new(
                progress,
                Some(self.deceleration * remaining),
                Some(-self.deceleration),
                Some(0.0),
            )
        };
        Ok(sample)
    }
}

impl TrapezoidalVelocityProfile {
    /**
     * Return the precomputed distance covered during acceleration.
     */
    pub fn acceleration_distance(&self) -> Scalar {
        self.acceleration_distance
    }

    /**
     * Return the precomputed distance covered at constant velocity.
     */
    pub fn cruise_distance(&self) -> Scalar {
        self.cruise_distance
    }

    /**
     * Return the acceleration-phase duration in seconds.
     */
    pub fn acceleration_time(&self) -> Scalar {
        self.acceleration_time
    }

    /**
     * Return the constant-velocity phase duration in seconds.
     */
    pub fn cruise_time(&self) -> Scalar {
        self.cruise_time
    }

    /**
     * Return the deceleration-phase duration in seconds.
     */
    pub fn deceleration_time(&self) -> Scalar {
        self.deceleration_time
    }

    /**
     * Return the peak normalized velocity in reciprocal seconds.
     */
    pub fn peak_velocity(&self) -> Scalar {
        self.cruise_velocity
    }
}

/**
 * Convert positive seconds to a whole-nanosecond duration by ceiling, which
 * keeps configured velocity and acceleration limits intact.
 */
fn represent_duration(seconds: Scalar) -> Result<Duration, ProfileError> {
    let nanos = (seconds * NANOS_PER_SECOND).ceil();
    if !nanos.is_finite() || nanos < 1.0 || nanos > u64::MAX as Scalar {
        return Err(ProfileError::UnrepresentableDuration);
    }
    Ok(Duration::from_nanos(nanos as u64))
}
