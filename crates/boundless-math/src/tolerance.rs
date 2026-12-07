use crate::{MathError, Scalar};

/** Absolute and relative bounds for explicit component-wise comparisons. */
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tolerance {
    absolute: Scalar,
    relative: Scalar,
}

impl Tolerance {
    /**
     * Construct bounds in component units and as a dimensionless ratio.
     * Reject negative or non-finite values.
     */
    pub fn new(absolute: Scalar, relative: Scalar) -> Result<Self, MathError> {
        if !absolute.is_finite() || !relative.is_finite() || absolute < 0.0 || relative < 0.0 {
            return Err(MathError::InvalidTolerance);
        }
        Ok(Self { absolute, relative })
    }

    /**
     * Compare finite values against the larger of the absolute bound and
     * the relative bound scaled by the largest magnitude. Non-finite values
     * always compare unequal.
     */
    pub fn matches(self, left: Scalar, right: Scalar) -> bool {
        if !left.is_finite() || !right.is_finite() {
            return false;
        }
        let difference = (left - right).abs();
        if difference <= self.absolute || self.relative == 0.0 {
            return difference <= self.absolute;
        }
        let scale = left.abs().max(right.abs());
        if difference.is_finite() {
            difference / scale <= self.relative
        } else {
            (left / scale - right / scale).abs() <= self.relative
        }
    }
}
