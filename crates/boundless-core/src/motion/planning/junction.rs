use boundless_math::{Scalar, Tolerance};

use crate::LinearPath;

/**
 * Determine whether adjacent linear paths have the same signed direction.
 *
 * Connectivity, compatible axis spaces, and positive metric lengths are
 * caller preconditions. Component ratios are compared directly so stationary
 * axes, reversals, corners, and incompatible progress scales remain distinct.
 */
pub(super) fn continuous(
    left: &LinearPath,
    left_length: Scalar,
    right: &LinearPath,
    right_length: Scalar,
) -> bool {
    if !left_length.is_finite()
        || !right_length.is_finite()
        || left_length <= 0.0
        || right_length <= 0.0
    {
        return false;
    }

    // Account for rounding in the length and ratio without an angular
    // tolerance or an absolute floor that could hide small moving axes.
    let tolerance = Tolerance::new(0.0, 2.0 * Scalar::EPSILON).expect("constant tolerance");
    let (left_start, left_target) = left.endpoints();
    let (right_start, right_target) = right.endpoints();
    let left_start = left_start.as_slice();
    let left_target = left_target.as_slice();
    let right_start = right_start.as_slice();
    let right_target = right_target.as_slice();

    left_start
        .iter()
        .zip(left_target)
        .zip(right_start.iter().zip(right_target))
        .all(
            |((&left_start, &left_target), (&right_start, &right_target))| {
                let left_displacement = left_target - left_start;
                let right_displacement = right_target - right_start;

                if left_displacement == 0.0 || right_displacement == 0.0 {
                    return left_displacement == 0.0 && right_displacement == 0.0;
                }
                if !left_displacement.is_finite()
                    || !right_displacement.is_finite()
                    || left_displacement.is_sign_negative() != right_displacement.is_sign_negative()
                {
                    return false;
                }

                let left_ratio = left_displacement / left_length;
                let right_ratio = right_displacement / right_length;
                // Subnormal ratios have already lost relative precision
                // and can round two different tangents to the same value.
                if !left_ratio.is_normal() || !right_ratio.is_normal() {
                    return false;
                }

                tolerance.matches(left_ratio, right_ratio)
            },
        )
}

#[cfg(test)]
mod tests {
    use super::continuous;
    use crate::{AxisSpace, LinearPath};
    use boundless_math::Scalar;

    /**
     * Construct a two-axis linear path for junction tests.
     */
    fn path(start: [Scalar; 2], target: [Scalar; 2]) -> LinearPath {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        LinearPath::new(
            space.position(start).unwrap(),
            space.position(target).unwrap(),
        )
        .unwrap()
    }

    /**
     * Accept collinear paths with matching normalized signed displacements.
     */
    #[test]
    fn accepts_same_direction_and_binary64_rounding() {
        let left = path([0.0, 0.0], [1.0, 1.0]);
        let right = path([1.0, 1.0], [2.0, 2.0]);
        assert!(continuous(&left, 2.0_f64.sqrt(), &right, 2.0_f64.sqrt()));

        let scaled_left = path([0.0, 0.0], [1.0, 3.0]);
        let scaled_right = path([1.0, 3.0], [3.0, 9.0]);
        assert!(continuous(&scaled_left, 3.0, &scaled_right, 6.0));
    }

    /**
     * Reject reversals, corners, and stationary-axis mismatches.
     */
    #[test]
    fn rejects_reversal_corner_and_stationary_mismatch() {
        let left = path([0.0, 0.0], [1.0, 0.0]);
        assert!(!continuous(&left, 1.0, &path([1.0, 0.0], [0.0, 0.0]), 1.0));
        assert!(!continuous(&left, 1.0, &path([1.0, 0.0], [1.0, 1.0]), 1.0));
        assert!(!continuous(
            &left,
            1.0,
            &path([1.0, 0.0], [2.0, 1.0]),
            2.0_f64.sqrt()
        ));
    }

    /**
     * Reject normalized components erased by binary64 underflow.
     */
    #[test]
    fn rejects_underflowed_nonzero_component() {
        let tiny = Scalar::from_bits(1);
        let left = path([0.0, 0.0], [tiny, 2.0]);
        let right = path([tiny, 2.0], [tiny * 2.0, 4.0]);
        assert!(!continuous(&left, 2.0, &right, 2.0));
        let left = path([0.0, 0.0], [tiny, 1.0]);
        let right = path([tiny, 1.0], [tiny * 5.0, 4.0]);
        assert!(!continuous(&left, 1.0, &right, 3.0));
    }

    /**
     * Reject distinct scaled directions outside the rounding allowance.
     */
    #[test]
    fn rejects_incompatible_scaled_directions() {
        let left = path([0.0, 0.0], [1.0, 2.0]);
        let right = path([1.0, 2.0], [2.0, 4.000_001]);
        assert!(!continuous(&left, 1.0, &right, 1.0));
    }
}
