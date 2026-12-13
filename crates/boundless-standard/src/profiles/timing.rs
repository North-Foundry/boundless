use std::time::Duration;

use boundless_sdk::{ProfileError, Scalar};

const NANOS_PER_SECOND: Scalar = 1_000_000_000.0;
// The first binary64 value above the largest representable u64 nanosecond count.
const MAX_DURATION_NANOS_EXCLUSIVE: Scalar = 18_446_744_073_709_551_616.0;

/**
 * Represent a positive duration in whole nanoseconds and derive a temporal
 * scale that keeps the evaluated profile aligned with it. Values that cannot
 * be represented by the existing u64-nanosecond range are rejected.
 */
pub(super) fn conservative_duration(seconds: Scalar) -> Result<(Duration, Scalar), ProfileError> {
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
