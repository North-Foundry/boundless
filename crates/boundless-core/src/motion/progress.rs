use std::time::Duration;

use boundless_math::Scalar;

/**
 * Round the ratio of a positive interior elapsed time to its duration.
 * Preserve representable ratios even when the integers cannot individually
 * be represented by a binary64 value.
 */
pub(super) fn elapsed_progress(elapsed: Duration, duration: Duration) -> Scalar {
    let elapsed_ns = elapsed.as_nanos();
    let duration_ns = duration.as_nanos();
    if duration_ns <= (1 << Scalar::MANTISSA_DIGITS) {
        return elapsed_ns as Scalar / duration_ns as Scalar;
    }

    let mut exponent = duration_ns.ilog2() - elapsed_ns.ilog2();
    let mut numerator = elapsed_ns << exponent;
    if numerator < duration_ns {
        numerator <<= 1;
        exponent += 1;
    }

    // The normalized ratio is in [1, 2). Generate its 52 fractional bits
    // in two chunks so each shifted numerator fits in u128 (Duration uses
    // at most 94 bits for nanoseconds).
    const FRACTION_BITS: u32 = Scalar::MANTISSA_DIGITS - 1;
    const CHUNK_BITS: u32 = FRACTION_BITS / 2;
    let shifted_prefix = numerator << CHUNK_BITS;
    let prefix = shifted_prefix / duration_ns;
    let shifted_remainder = (shifted_prefix % duration_ns) << CHUNK_BITS;
    let mut significand = (prefix << CHUNK_BITS) + shifted_remainder / duration_ns;
    let twice_remainder = (shifted_remainder % duration_ns) * 2;
    if twice_remainder > duration_ns
        || (twice_remainder == duration_ns && !significand.is_multiple_of(2))
    {
        significand += 1;
    }

    let ratio = significand as Scalar * (2.0 as Scalar).powi(-((FRACTION_BITS + exponent) as i32));
    // Keep an interior time distinct from the final endpoint.
    ratio.min(Scalar::next_down(1.0))
}
