use boundless_math::{Scalar, Tolerance};

use crate::{Geometry, Path};

/**
 * Determine whether adjacent paths have compatible physical tangent vectors.
 *
 * Connectivity, compatible axis spaces, and positive metric lengths are
 * caller preconditions. A false result conservatively requires a stop.
 */
pub(super) fn continuous(
    left: &Geometry,
    left_length: Scalar,
    right: &Geometry,
    right_length: Scalar,
) -> bool {
    if !left_length.is_finite()
        || !right_length.is_finite()
        || left_length <= 0.0
        || right_length <= 0.0
    {
        return false;
    }
    let dimension = left.axis_space().dimension();
    if dimension != right.axis_space().dimension() {
        return false;
    }

    // Only allow component differences attributable to derivative and length
    // rounding; an angular tolerance could admit a physically large jump.
    let tolerance = Tolerance::new(0.0, 2.0 * Scalar::EPSILON).expect("constant tolerance");
    (0..dimension).all(|axis| {
        match (
            endpoint_tangent(left, left_length, axis, false),
            endpoint_tangent(right, right_length, axis, true),
        ) {
            (Some(left), Some(right)) => {
                if left == 0.0 || right == 0.0 {
                    left == right
                } else if !left.is_finite()
                    || !right.is_finite()
                    || !left.is_normal()
                    || !right.is_normal()
                    || left.is_sign_negative() != right.is_sign_negative()
                {
                    false
                } else {
                    tolerance.matches(left, right)
                }
            }
            _ => false,
        }
    })
}

/**
 * Return the signed unit tangent at one endpoint using measured physical length.
 */
fn endpoint_tangent(
    geometry: &Geometry,
    length: Scalar,
    axis: usize,
    at_start: bool,
) -> Option<Scalar> {
    if let Some(linear) = geometry.linear() {
        let (start, target) = linear.endpoints();
        let displacement = target.as_slice()[axis] - start.as_slice()[axis];
        let tangent = displacement / length;
        if !displacement.is_finite()
            || !tangent.is_finite()
            || (displacement != 0.0 && tangent == 0.0)
        {
            return None;
        }
        return Some(tangent);
    }

    let curve = geometry.curve()?;
    let endpoint = if at_start { 0.0 } else { 1.0 };
    let derivative = curve.derivatives(endpoint, axis).ok()?.first;
    let tangent = derivative / length;
    if !derivative.is_finite() || !tangent.is_finite() || (derivative != 0.0 && tangent == 0.0) {
        return None;
    }
    Some(tangent)
}

#[cfg(test)]
mod tests {
    use super::continuous;
    use crate::{AxisSpace, Geometry, LinearPath};
    use boundless_math::Scalar;

    /**
     * Construct a two-axis line for geometric junction tests.
     */
    fn path(start: [Scalar; 2], target: [Scalar; 2]) -> Geometry {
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
        .into()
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
