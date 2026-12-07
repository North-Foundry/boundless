use std::time::Duration;

use boundless_math::Scalar;

use super::PlanningError;

/**
 * Quantize a duration from a positive length and rate using upward nanosecond
 * rounding. A quotient that underflows is still a positive one-nanosecond move.
 * Keep whole seconds separate so large durations retain their binary64 value.
 */
pub(super) fn feed_duration(length: Scalar, per_second: Scalar) -> Result<Duration, PlanningError> {
    let seconds = length / per_second;
    // The binary64 representation of u64::MAX is 2^64, one past the limit.
    if !seconds.is_finite() || seconds >= u64::MAX as Scalar {
        return Err(PlanningError::UnrepresentableDuration);
    }
    let whole_seconds = seconds.floor();
    let fractional_nanos = ((seconds - whole_seconds) * 1_000_000_000.0).ceil() as u64;
    let duration = Duration::from_secs(whole_seconds as u64)
        .checked_add(Duration::from_nanos(fractional_nanos))
        .ok_or(PlanningError::UnrepresentableDuration)?;
    Ok(duration.max(Duration::from_nanos(1)))
}
