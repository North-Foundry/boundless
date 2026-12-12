use boundless_math::Scalar;

use crate::{AxisSpace, MotionError};

/// A deterministic geometric path in a fixed, ordered abstract axis space.
pub trait Path {
    /**
     * Opt into analytical curve diagnostics. Sampling-only paths may omit this.
     */
    fn arc_length_path(&self) -> Option<&dyn crate::ArcLengthPath> {
        None
    }

    /**
     * Return the immutable axis space used for every sample of this path.
     */
    fn axis_space(&self) -> &AxisSpace;

    /**
     * Report whether every coordinate is affine in progress between the
     * sampled endpoints. Override only if this holds across the entire path.
     */
    fn has_linear_progress(&self) -> bool {
        false
    }

    /**
     * Borrow an authoritative affine displacement when endpoint subtraction
     * does not preserve the path's direction. Return a fixed, finite slice
     * in axis order only for affine paths. It must drive interior samples
     * and agree with the endpoints up to coordinate rounding.
     */
    fn local_displacement(&self) -> Option<&[Scalar]> {
        None
    }

    /**
     * Write every coordinate in axis-space order for finite progress in [0, 1].
     * Reject invalid progress, an incorrect slice length, or a non-finite result.
     * Return the exact start and target coordinates at progress zero and one.
     * The caller must discard the output if an error is returned.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError>;
}

/**
 * Check normalized progress and output slice length for a path implementation.
 */
pub fn validate_path_sample(
    axis_space: &AxisSpace,
    progress: Scalar,
    output: &[Scalar],
) -> Result<(), MotionError> {
    if !(0.0..=1.0).contains(&progress) {
        return Err(MotionError::InvalidProgress(progress));
    }
    let expected = axis_space.dimension();
    if output.len() != expected {
        return Err(MotionError::OutputDimension {
            expected,
            actual: output.len(),
        });
    }
    Ok(())
}

/**
 * Call a path after clearing the buffer, detecting unwritten and non-finite
 * coordinates even when a custom implementation reports success.
 */
pub(super) fn sample_checked(
    path: &dyn Path,
    progress: Scalar,
    output: &mut [Scalar],
) -> Result<(), MotionError> {
    validate_path_sample(path.axis_space(), progress, output)?;
    output.fill(Scalar::NAN);
    path.sample(progress, output)?;
    if let Some(index) = output.iter().position(|coordinate| !coordinate.is_finite()) {
        return Err(MotionError::NonFiniteCoordinate { index });
    }
    Ok(())
}
