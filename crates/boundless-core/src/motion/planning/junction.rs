use super::JunctionCondition;
use boundless_math::{Scalar, Tolerance};

use crate::{Geometry, Path};

/**
 * Determine whether adjacent paths have compatible physical tangent vectors.
 *
 * Connectivity, compatible axis spaces, and positive metric lengths are
 * caller preconditions. A false result conservatively requires a stop.
 */
#[cfg(test)]
pub(super) fn continuous(
    left: &Geometry,
    left_length: Scalar,
    right: &Geometry,
    right_length: Scalar,
) -> bool {
    assess(left, left_length, right, right_length) == JunctionCondition::Continuous
}

/**
 * Distinguish an unavailable or unrepresentable tangent from two finite
 * directions that disagree. No direction is inferred from sampled points.
 */
pub(super) fn assess(
    left: &Geometry,
    left_length: Scalar,
    right: &Geometry,
    right_length: Scalar,
) -> JunctionCondition {
    if !left_length.is_finite()
        || !right_length.is_finite()
        || left_length <= 0.0
        || right_length <= 0.0
    {
        return JunctionCondition::UnrepresentableTangent;
    }
    // Only allow component differences attributable to derivative and length
    // rounding; an angular tolerance could admit a physically large jump.
    // Curves add basis construction, endpoint translation and arc-length
    // scaling. Use the existing profile round-trip budget for that case.
    let ulps = if left.linear().is_some() && right.linear().is_some() {
        2.0
    } else {
        16.0
    };
    let tolerance = Tolerance::new(0.0, ulps * Scalar::EPSILON).expect("constant tolerance");
    let invalid = JunctionCondition::UnrepresentableTangent;
    let result = check_derivatives(left, right, invalid, |a, b| {
        let (Some(a), Some(b)) = (tangent(a, left_length), tangent(b, right_length)) else {
            return Err(invalid);
        };
        if (a == 0.0) != (b == 0.0)
            || (a != 0.0
                && (a.is_sign_negative() != b.is_sign_negative() || !tolerance.matches(a, b)))
        {
            return Err(JunctionCondition::IncompatibleTangents);
        }
        Ok(())
    });
    result.err().unwrap_or(JunctionCondition::Continuous)
}

/**
 * Return the signed unit tangent using the measured physical length.
 */
fn tangent(derivative: Scalar, length: Scalar) -> Option<Scalar> {
    let tangent = derivative / length;
    (derivative == 0.0 || tangent.is_normal()).then_some(tangent)
}

/**
 * Select ordinary endpoint differences once per join. Trimmed lines
 * retain their local displacement and curves use one-sided derivatives.
 */
fn check_derivatives<E>(
    left: &Geometry,
    right: &Geometry,
    unavailable: E,
    check: impl Fn(Scalar, Scalar) -> Result<(), E>,
) -> Result<(), E> {
    let dimension = left.axis_space().dimension();
    if dimension != right.axis_space().dimension() {
        return Err(unavailable);
    }
    if let (Some(left), Some(right)) = (left.linear(), right.linear())
        && left.local_displacement().is_none()
        && right.local_displacement().is_none()
    {
        let (left_start, left_end) = left.endpoints();
        let (right_start, right_end) = right.endpoints();
        let left = left_start.as_slice().iter().zip(left_end.as_slice());
        let right = right_start.as_slice().iter().zip(right_end.as_slice());
        for ((start, end), (next_start, next_end)) in left.zip(right) {
            check(end - start, next_end - next_start)?;
        }
    } else {
        for axis in 0..dimension {
            let (Some(a), Some(b)) = (
                endpoint_derivative(left, axis, false),
                endpoint_derivative(right, axis, true),
            ) else {
                return Err(unavailable);
            };
            check(a, b)?;
        }
    }
    Ok(())
}

/**
 * Read the signed coordinate derivative on the interior side of the junction.
 */
fn endpoint_derivative(geometry: &Geometry, axis: usize, at_start: bool) -> Option<Scalar> {
    if let Some(line) = geometry.linear() {
        if let Some(displacement) = line.local_displacement() {
            return displacement.get(axis).copied();
        }
        let (start, target) = line.endpoints();
        Some(target.as_slice()[axis] - start.as_slice()[axis])
    } else {
        let endpoint = if at_start { 0.0 } else { 1.0 };
        Some(geometry.curve()?.derivatives(endpoint, axis).ok()?.first)
    }
}

/**
 * Check the realized vectors after both profiles have been quantized.
 * Allow two endpoint conversions and one tangent comparison, with a
 * small reserve for the final products. Never accept a lost moving axis.
 */
pub(super) fn velocities_match(
    left: &Geometry,
    exit: Scalar,
    right: &Geometry,
    entry: Scalar,
) -> bool {
    let tolerance = Tolerance::new(0.0, 64.0 * Scalar::EPSILON).expect("constant tolerance");
    let affine = left.linear().is_some() && right.linear().is_some();
    check_derivatives(left, right, (), |a, b| {
        let matches = if a == 0.0 || b == 0.0 {
            a == b
        } else {
            let (v, w) = (a * exit, b * entry);
            // An affine product can be representable below the normal range.
            // Require exact agreement there, and reject a lost moving axis.
            if affine && v == w {
                v != 0.0 && v.is_finite()
            } else {
                v.is_normal() && w.is_normal() && tolerance.matches(v, w)
            }
        };
        matches.then_some(()).ok_or(())
    })
    .is_ok()
}

#[cfg(test)]
mod velocity_tests;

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
     * A nonzero tangent cannot disappear when scaling the two velocities.
     */
    #[test]
    fn rejects_lost_moving_axes_after_fitting() {
        let left = path([0.0, 0.0], [1.0, 1e-305]);
        let right = path([1.0, 1e-305], [2.0, 2e-305]);
        assert!(!super::velocities_match(&left, 1e-20, &right, 1e-20));
        assert!(!super::velocities_match(&left, 1e-4, &right, 2e-4));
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
