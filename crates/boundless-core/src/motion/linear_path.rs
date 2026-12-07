use boundless_math::{Scalar, interpolate_component};

use crate::{AxisSpace, MotionError, Path, Position, validate_path_sample};

/// A straight path through coordinate space, including stationary paths.
#[derive(Clone, Debug)]
pub struct LinearPath {
    start: Position,
    target: Position,
}

impl LinearPath {
    /**
     * Store endpoints after checking their complete axis-space definitions.
     */
    pub fn new(start: Position, target: Position) -> Result<Self, MotionError> {
        if !start.axis_space().is_compatible(target.axis_space()) {
            return Err(MotionError::IncompatibleAxisSpace);
        }
        Ok(Self { start, target })
    }

    /**
     * Borrow the validated endpoints for linear planning.
     */
    pub(super) fn endpoints(&self) -> (&Position, &Position) {
        (&self.start, &self.target)
    }
}

impl Path for LinearPath {
    /**
     * Return the ordered axis definitions shared by both endpoints.
     */
    fn axis_space(&self) -> &AxisSpace {
        self.start.axis_space()
    }

    /**
     * Report the affine progress law of this straight path.
     */
    fn has_linear_progress(&self) -> bool {
        true
    }

    /**
     * Sample each axis from its stored endpoints using the same normalized
     * progress. Preserve the exact coordinates at progress zero and one.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(self.axis_space(), progress, output)?;
        let start = self.start.as_slice();
        let target = self.target.as_slice();
        match progress {
            0.0 => output.copy_from_slice(start),
            1.0 => output.copy_from_slice(target),
            _ => {
                for ((&start, &target), coordinate) in start.iter().zip(target).zip(output) {
                    *coordinate = interpolate_component(start, target, progress)?;
                }
            }
        }
        Ok(())
    }
}
