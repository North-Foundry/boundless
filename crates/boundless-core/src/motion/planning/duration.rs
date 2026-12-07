use std::time::Duration;

use boundless_math::Scalar;

use super::PlanningError;
use crate::FeedRate;

const NANOS_PER_SECOND: u128 = 1_000_000_000;
const MAX_DURATION_NANOS: u128 = Duration::MAX.as_nanos();

/**
 * Round the ratio of a positive length and feed upward to the next integer
 * nanosecond. Use the feed's exact seconds basis to avoid rounding a per-minute
 * conversion before the division.
 */
pub(super) fn feed_duration(length: Scalar, feed: FeedRate) -> Result<Duration, PlanningError> {
    let (length_significand, length_exponent) = binary_parts(length);
    let (feed_significand, feed_exponent) = binary_parts(feed.value());
    let numerator = length_significand * u128::from(feed.unit().seconds()) * NANOS_PER_SECOND;
    let nanos = ceil_scaled_ratio(numerator, feed_significand, length_exponent - feed_exponent)?;
    if nanos > MAX_DURATION_NANOS {
        return Err(PlanningError::UnrepresentableDuration);
    }
    Ok(Duration::new(
        (nanos / NANOS_PER_SECOND) as u64,
        (nanos % NANOS_PER_SECOND) as u32,
    ))
}

/**
 * Decompose a positive finite binary64 value into an integer significand and
 * the exponent of two that scales it, including subnormal inputs.
 */
fn binary_parts(value: Scalar) -> (u128, i32) {
    let bits = value.to_bits();
    let fraction = u128::from(bits & ((1 << 52) - 1));
    let biased_exponent = (bits >> 52) as i32;
    if biased_exponent == 0 {
        (fraction, -1074)
    } else {
        (fraction | (1 << 52), biased_exponent - 1075)
    }
}

/**
 * Divide two integers with a power-of-two scale and a checked ceiling.
 * When a scaled numerator would exceed u128, extend its quotient one bit
 * at a time using the remainder, so neither intermediate needs a wider type.
 */
fn ceil_scaled_ratio(
    numerator: u128,
    denominator: u128,
    exponent: i32,
) -> Result<u128, PlanningError> {
    if exponent < 0 {
        let shift = exponent.unsigned_abs();
        if shift > denominator.leading_zeros() {
            return Ok(1);
        }
        return Ok(numerator.div_ceil(denominator << shift));
    }

    let shift = exponent as u32;
    if shift <= numerator.leading_zeros() {
        return Ok((numerator << shift).div_ceil(denominator));
    }

    let mut quotient = numerator / denominator;
    let mut remainder = numerator % denominator;
    for _ in 0..shift {
        if quotient > MAX_DURATION_NANOS {
            return Err(PlanningError::UnrepresentableDuration);
        }
        remainder *= 2;
        quotient = quotient * 2 + remainder / denominator;
        remainder %= denominator;
    }
    Ok(quotient + u128::from(remainder != 0))
}
