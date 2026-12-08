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
    scaled_duration(length, feed.value(), u128::from(feed.unit().seconds()))
        .ok_or(PlanningError::UnrepresentableDuration)
}

/**
 * Round a positive distance divided by a positive speed per second up to the
 * next whole nanosecond, using both binary64 inputs exactly.
 */
pub(in crate::motion) fn distance_duration(
    distance: Scalar,
    speed_per_second: Scalar,
) -> Option<Duration> {
    scaled_duration(distance, speed_per_second, 1)
}

/**
 * Calculate time with the supplied speed's exact integer seconds basis.
 */
fn scaled_duration(length: Scalar, speed: Scalar, seconds_basis: u128) -> Option<Duration> {
    let (length_significand, length_exponent) = binary_parts(length);
    let (speed_significand, speed_exponent) = binary_parts(speed);
    let numerator = length_significand * seconds_basis * NANOS_PER_SECOND;
    let nanos = ceil_scaled_ratio(
        numerator,
        speed_significand,
        length_exponent - speed_exponent,
    )?;
    if nanos > MAX_DURATION_NANOS {
        return None;
    }
    Some(Duration::new(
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
fn ceil_scaled_ratio(numerator: u128, denominator: u128, exponent: i32) -> Option<u128> {
    if exponent < 0 {
        let shift = exponent.unsigned_abs();
        if shift > denominator.leading_zeros() {
            return Some(1);
        }
        return Some(numerator.div_ceil(denominator << shift));
    }

    let shift = exponent as u32;
    if shift <= numerator.leading_zeros() {
        return Some((numerator << shift).div_ceil(denominator));
    }

    let mut quotient = numerator / denominator;
    let mut remainder = numerator % denominator;
    for _ in 0..shift {
        if quotient > MAX_DURATION_NANOS {
            return None;
        }
        remainder *= 2;
        quotient = quotient * 2 + remainder / denominator;
        remainder %= denominator;
    }
    Some(quotient + u128::from(remainder != 0))
}
