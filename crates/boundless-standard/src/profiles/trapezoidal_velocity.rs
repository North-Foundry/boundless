use std::time::Duration;

use boundless_sdk::*;

mod boundaries;

const NANOS_PER_SECOND: Scalar = 1_000_000_000.0;
// The first binary64 value above the largest representable u64 nanosecond count.
const MAX_DURATION_NANOS_EXCLUSIVE: Scalar = 18_446_744_073_709_551_616.0;

/// A finite forward normalized movement with trapezoidal or triangular velocity.
///
/// Rest-to-rest profiles use conservative temporal dilation. Profiles with
/// pinned boundary velocities fit their ramp and cruise phases directly to the
/// represented duration. Their cruise velocity can be below either boundary.
/// Acceleration is discontinuous at phase transitions, so jerk is undefined
/// there and this profile is not jerk-limited.
pub struct TrapezoidalVelocityProfile {
    total_duration: Duration,
    boundaries: Option<(Scalar, Scalar)>,
    time_scale: Scalar,
    acceleration_time: Scalar,
    cruise_time: Scalar,
    deceleration_time: Scalar,
    acceleration: Scalar,
    deceleration: Scalar,
    cruise_velocity: Scalar,
    acceleration_distance: Scalar,
    braking_start_progress: Scalar,
    cruise_distance: Scalar,
}

impl TrapezoidalVelocityProfile {
    /**
     * Precompute phase boundaries for a unit normalized movement and dilate
     * them conservatively to the represented duration.
     */
    pub fn new(
        max_velocity: Scalar,
        max_acceleration: Scalar,
        max_deceleration: Scalar,
    ) -> Result<Self, ProfileError> {
        validate_limits(max_velocity, max_acceleration, max_deceleration)?;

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
        for (operation, value, allow_zero) in [
            ("acceleration duration", acceleration_time, false),
            ("deceleration duration", deceleration_time, false),
            ("cruise duration", cruise_time, true),
        ] {
            if !value.is_finite() || value < 0.0 || (!allow_zero && value == 0.0) {
                return Err(ProfileError::NumericalFailure { operation });
            }
        }

        let total_seconds = acceleration_time + cruise_time + deceleration_time;
        if !total_seconds.is_finite() || total_seconds <= 0.0 {
            return Err(ProfileError::NumericalFailure {
                operation: "total duration",
            });
        }
        let (total_duration, time_scale) = conservative_duration(total_seconds)?;

        Ok(Self {
            total_duration,
            boundaries: None,
            time_scale,
            acceleration_time,
            cruise_time,
            deceleration_time,
            acceleration: max_acceleration,
            deceleration: max_deceleration,
            cruise_velocity: velocity,
            acceleration_distance,
            braking_start_progress: if cruise_time > 0.0 {
                (1.0 - deceleration_distance).max(acceleration_distance)
            } else {
                acceleration_distance
            }
            .min(Scalar::next_down(1.0)),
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
     * Evaluate the continuous profile at scaled time and apply the matching
     * derivative scales. At phase boundaries acceleration uses the following
     * phase's value and jerk is unavailable. At exact endpoints acceleration
     * uses the interior one-sided value and jerk is unavailable.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.total_duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.total_duration,
            });
        }
        if let Some((entry, exit)) = self.boundaries {
            return Ok(self.sample_with_boundaries(elapsed, entry, exit));
        }
        let inverse_scale = self.time_scale.recip();
        let acceleration_scale = inverse_scale * inverse_scale;
        let jerk_scale = acceleration_scale * inverse_scale;
        let acceleration = self.acceleration * acceleration_scale;
        let deceleration = self.deceleration * acceleration_scale;
        if elapsed.is_zero() {
            return Ok(ProfileSample::new(0.0, Some(0.0), Some(acceleration), None));
        }
        if elapsed == self.total_duration {
            return Ok(ProfileSample::new(
                1.0,
                Some(0.0),
                Some(-deceleration),
                None,
            ));
        }

        let time = elapsed.as_secs_f64() / self.time_scale;
        let cruise_end = self.acceleration_time + self.cruise_time;

        // Use the same progress bound on both sides of each join so that
        // independently rounded phase integrals cannot step backward.
        let interior_limit = Scalar::next_down(1.0);
        let acceleration_end_progress = self.acceleration_distance.min(interior_limit);
        let braking_start_progress = self.braking_start_progress;
        if time == self.acceleration_time {
            return Ok(ProfileSample::new(
                acceleration_end_progress,
                Some(self.cruise_velocity * inverse_scale),
                Some(if self.cruise_time > 0.0 {
                    0.0
                } else {
                    -self.deceleration * acceleration_scale
                }),
                None,
            ));
        }
        if self.cruise_time > 0.0 && time == cruise_end {
            return Ok(ProfileSample::new(
                braking_start_progress,
                Some(self.cruise_velocity * inverse_scale),
                Some(-self.deceleration * acceleration_scale),
                None,
            ));
        }

        let sample = if time < self.acceleration_time {
            let progress = (0.5 * self.acceleration * time * time).min(acceleration_end_progress);
            ProfileSample::new(
                progress,
                Some(self.acceleration * time),
                Some(self.acceleration),
                Some(0.0),
            )
        } else if time < cruise_end {
            let local = time - self.acceleration_time;
            let progress = (acceleration_end_progress + self.cruise_velocity * local)
                .min(braking_start_progress);
            ProfileSample::new(progress, Some(self.cruise_velocity), Some(0.0), Some(0.0))
        } else {
            // Subtract before converting to seconds to retain the final ticks.
            let remaining = ((self.total_duration - elapsed).as_secs_f64() / self.time_scale)
                .min(self.deceleration_time);
            let progress = (1.0 - 0.5 * self.deceleration * remaining * remaining)
                .clamp(braking_start_progress, interior_limit);
            ProfileSample::new(
                progress,
                Some(self.deceleration * remaining),
                Some(-self.deceleration),
                Some(0.0),
            )
        };
        Ok(ProfileSample::new(
            sample.progress(),
            sample.velocity().map(|value| value * inverse_scale),
            sample
                .acceleration()
                .map(|value| value * acceleration_scale),
            sample.jerk().map(|value| value * jerk_scale),
        ))
    }
}

impl TrapezoidalVelocityProfile {
    /**
     * Return the conservative temporal dilation factor, always at least one.
     */
    pub fn time_scale(&self) -> Scalar {
        self.time_scale
    }

    /**
     * Return the distance covered during the initial ramp; dilation preserves it.
     */
    pub fn acceleration_distance(&self) -> Scalar {
        self.acceleration_distance
    }

    /**
     * Return the distance covered at constant velocity.
     */
    pub fn cruise_distance(&self) -> Scalar {
        self.cruise_distance
    }

    /**
     * Return the effective initial ramp duration in seconds.
     */
    pub fn acceleration_time(&self) -> Scalar {
        self.acceleration_time * self.time_scale
    }

    /**
     * Return the effective constant-velocity phase duration in seconds.
     */
    pub fn cruise_time(&self) -> Scalar {
        self.cruise_time * self.time_scale
    }

    /**
     * Return the effective final ramp duration in seconds.
     */
    pub fn deceleration_time(&self) -> Scalar {
        self.deceleration_time * self.time_scale
    }

    /**
     * Return the effective peak normalized velocity in reciprocal seconds.
     */
    pub fn peak_velocity(&self) -> Scalar {
        let (entry, exit) = self.boundaries.unwrap_or_default();
        self.cruise_velocity.max(entry).max(exit) / self.time_scale
    }
}

/**
 * Represent a positive duration in whole nanoseconds and derive a temporal
 * scale that keeps the evaluated profile aligned with it. Values that cannot
 * be represented by the existing u64-nanosecond range are rejected.
 */
fn conservative_duration(seconds: Scalar) -> Result<(Duration, Scalar), ProfileError> {
    let mut duration = represent_duration(seconds)?;
    for _ in 0..4 {
        let effective = duration.as_secs_f64();
        if effective >= seconds {
            let time_scale = effective / seconds;
            if time_scale.is_finite() && time_scale >= 1.0 {
                return Ok((duration, time_scale));
            }
            return Err(ProfileError::NumericalFailure {
                operation: "temporal dilation",
            });
        }
        let deficit = ((seconds - effective) * NANOS_PER_SECOND).ceil();
        if !deficit.is_finite() || deficit < 1.0 || deficit >= MAX_DURATION_NANOS_EXCLUSIVE {
            return Err(ProfileError::NumericalFailure {
                operation: "duration reconciliation",
            });
        }
        let extra = Duration::from_nanos(deficit as u64);
        duration = duration
            .checked_add(extra)
            .ok_or(ProfileError::UnrepresentableDuration)?;
    }
    Err(ProfileError::NumericalFailure {
        operation: "duration reconciliation",
    })
}

/**
 * Convert positive seconds to whole nanoseconds by ceiling. The supported
 * range is one through u64::MAX nanoseconds; values at or above 2^64
 * nanoseconds are rejected explicitly instead of relying on saturating casts.
 */
fn represent_duration(seconds: Scalar) -> Result<Duration, ProfileError> {
    if !seconds.is_finite() || seconds <= 0.0 {
        return Err(ProfileError::UnrepresentableDuration);
    }
    let nanos = (seconds * NANOS_PER_SECOND).ceil();
    if !nanos.is_finite() || nanos < 1.0 || nanos >= MAX_DURATION_NANOS_EXCLUSIVE {
        return Err(ProfileError::UnrepresentableDuration);
    }
    Ok(Duration::from_nanos(nanos as u64))
}

/**
 * Validate positive finite derivative limits for both profile constructors.
 */
fn validate_limits(
    max_velocity: Scalar,
    max_acceleration: Scalar,
    max_deceleration: Scalar,
) -> Result<(), ProfileError> {
    for (parameter, value) in [
        ("max_velocity", max_velocity),
        ("max_acceleration", max_acceleration),
        ("max_deceleration", max_deceleration),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(ProfileError::InvalidParameter { parameter, value });
        }
    }

    Ok(())
}

/**
 * Permit eight representable steps of conversion noise at the speed cap.
 */
pub(super) fn validate_boundary(
    parameter: &'static str,
    speed: Scalar,
    cap: Scalar,
) -> Result<(), ProfileError> {
    if !speed.is_finite() || speed < 0.0 || (speed > cap && speed.to_bits() - cap.to_bits() > 8) {
        return Err(ProfileError::InvalidParameter {
            parameter,
            value: speed,
        });
    }
    Ok(())
}
