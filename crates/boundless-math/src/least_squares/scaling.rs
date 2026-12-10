use crate::Scalar;

/// Split one finite, nonzero scalar into a fraction and a power-of-two exponent.
///
/// The fraction is in `[0.5, 2)`. Subnormal inputs are normalized exactly the
/// same way as normal inputs, so extreme scales do not lose the exponent.
fn decompose(value: Scalar) -> (Scalar, i32) {
    let bits = value.to_bits();
    let sign = if bits & (1u64 << 63) == 0 { 1.0 } else { -1.0 };
    let exponent_bits = ((bits >> 52) & 0x7ff) as i32;
    let fraction_bits = bits & 0x000f_ffff_ffff_ffff;
    if exponent_bits == 0 {
        let fraction = fraction_bits as Scalar / (1u64 << 52) as Scalar;
        (sign * fraction, -1022)
    } else {
        let fraction = 1.0 + fraction_bits as Scalar / (1u64 << 52) as Scalar;
        (sign * fraction, exponent_bits - 1023)
    }
}

/**
 * Multiply a normalized fraction by an exact power of two.
 *
 * The exponent is applied in bounded chunks so intermediate scaling never
 * overflows merely because the final result is representable. A genuinely
 * unrepresentable result still becomes infinite or zero.
 */
fn scale_power_of_two(mut value: Scalar, mut exponent: i32) -> Scalar {
    while exponent > 1000 {
        value *= 2.0_f64.powi(1000);
        exponent -= 1000;
        if !value.is_finite() {
            return value;
        }
    }
    while exponent < -1000 {
        value *= 2.0_f64.powi(-1000);
        exponent += 1000;
        if value == 0.0 {
            return value;
        }
    }
    value * 2.0_f64.powi(exponent)
}

/**
 * Multiply one product of finite factors without premature overflow or
 * underflow.
 *
 * The product is accumulated in mantissa-exponent form and scaled once at the
 * end. A zero factor yields zero. Nonfinite factors are returned unchanged so
 * callers can decide whether they are valid inputs.
 */
pub(crate) fn stable_product(factors: &[Scalar]) -> Scalar {
    if factors.iter().any(|factor| !factor.is_finite()) {
        return factors
            .iter()
            .copied()
            .find(|factor| !factor.is_finite())
            .unwrap_or(Scalar::NAN);
    }
    if factors.contains(&0.0) {
        return 0.0;
    }
    let mut mantissa = 1.0;
    let mut exponent = 0i32;
    for factor in factors {
        let (value, power) = decompose(*factor);
        mantissa *= value;
        exponent = exponent.saturating_add(power);
    }
    normalize_and_scale(mantissa, exponent)
}

/**
 * Divide a product of finite numerator factors by a product of finite
 * denominator factors without forming an intermediate product at the original
 * scale.
 *
 * This is the numerical primitive used for singular-value reconstruction. It
 * avoids expressions such as `scale * sigma * sigma`, whose intermediate
 * overflow can silently turn a representable solution into zero. A zero
 * denominator produces a nonfinite result, which the caller must reject.
 */
pub(crate) fn stable_ratio(numerators: &[Scalar], denominators: &[Scalar]) -> Scalar {
    if numerators
        .iter()
        .chain(denominators)
        .any(|factor| !factor.is_finite())
    {
        return Scalar::NAN;
    }
    if numerators.contains(&0.0) {
        return 0.0;
    }
    if denominators.contains(&0.0) {
        return Scalar::INFINITY;
    }
    let mut mantissa = 1.0;
    let mut exponent = 0i32;
    for numerator in numerators {
        let (value, power) = decompose(*numerator);
        mantissa *= value;
        exponent = exponent.saturating_add(power);
    }
    for denominator in denominators {
        let (value, power) = decompose(*denominator);
        mantissa /= value;
        exponent = exponent.saturating_sub(power);
    }
    normalize_and_scale(mantissa, exponent)
}

/**
 * Normalize a mantissa into `[1, 2)` and apply its power-of-two exponent.
 */
fn normalize_and_scale(mut mantissa: Scalar, mut exponent: i32) -> Scalar {
    if mantissa == 0.0 || !mantissa.is_finite() {
        return mantissa;
    }
    while mantissa.abs() < 1.0 {
        mantissa *= 2.0;
        exponent = exponent.saturating_sub(1);
    }
    while mantissa.abs() >= 2.0 {
        mantissa *= 0.5;
        exponent = exponent.saturating_add(1);
    }
    scale_power_of_two(mantissa, exponent)
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Verify that extreme products and ratios preserve representable results.
     */
    #[test]
    fn scales_extreme_products_and_ratios() {
        let root = std::f64::consts::SQRT_2;
        let product = stable_product(&[1e308, root]);
        assert!((product / (root * 1e308) - 1.0).abs() < 1e-14);
        assert!((stable_product(&[1e-300, 1e300]) - 1.0).abs() < 1e-15);
        assert_eq!(stable_product(&[Scalar::MAX, 0.5]), Scalar::MAX / 2.0);
        let ratio = stable_ratio(&[2.0], &[1e308, 2.0_f64.sqrt(), 2.0_f64.sqrt()]);
        assert!((ratio / 1e-308 - 1.0).abs() < 1e-12, "ratio {ratio}");
        let large = stable_ratio(&[1.0], &[1e-308]);
        assert!((large / 1e308 - 1.0).abs() < 1e-14, "ratio {large}");
        let representable = stable_ratio(&[1e-300], &[1e-308]);
        assert!(
            (representable / 1e8 - 1.0).abs() < 1e-14,
            "ratio {representable}"
        );
        assert_eq!(stable_ratio(&[1.0], &[0.0]), Scalar::INFINITY);
        assert_eq!(stable_ratio(&[0.0], &[1e-308]), 0.0);
    }
}
