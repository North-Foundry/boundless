use boundless_math::{Scalar, interpolate_component};
use std::sync::Arc;

use crate::{AxisSpace, MotionError, Path, Position, validate_path_sample};

/// A straight path through coordinate space, including stationary paths.
#[derive(Clone, Debug)]
pub struct LinearPath {
    start: Position,
    target: Position,
    local_displacement: Option<Arc<[Scalar]>>,
}

impl LinearPath {
    /**
     * Store endpoints after checking their complete axis-space definitions.
     */
    pub fn new(start: Position, target: Position) -> Result<Self, MotionError> {
        if !start.axis_space().is_compatible(target.axis_space()) {
            return Err(MotionError::IncompatibleAxisSpace);
        }
        Ok(Self {
            start,
            target,
            local_displacement: None,
        })
    }

    /**
     * Borrow the validated endpoints for linear planning.
     */
    pub fn endpoints(&self) -> (&Position, &Position) {
        (&self.start, &self.target)
    }

    /**
     * Measure the actual affine parameterization in homogeneous coordinates.
     */
    pub fn euclidean_length(&self) -> Result<crate::PathLength, crate::MetricError> {
        super::metric::measure_affine(&self.start, &self.target, self.local_displacement())
    }

    /**
     * Construct a trimmed line with its authoritative local affine
     * displacement while retaining the exact represented endpoints.
     */
    pub(super) fn with_local_displacement(
        start: Position,
        target: Position,
        displacement: Vec<Scalar>,
    ) -> Result<Self, MotionError> {
        if !start.axis_space().is_compatible(target.axis_space()) {
            return Err(MotionError::IncompatibleAxisSpace);
        }
        if displacement.len() != start.as_slice().len() {
            return Err(MotionError::OutputDimension {
                expected: start.as_slice().len(),
                actual: displacement.len(),
            });
        }
        for (index, ((&origin, &endpoint), &delta)) in start
            .as_slice()
            .iter()
            .zip(target.as_slice())
            .zip(&displacement)
            .enumerate()
        {
            let attached = delta.mul_add(1.0, origin);
            let scale = origin.abs().max(endpoint.abs()).max(delta.abs());
            let rounding = (8.0 * Scalar::EPSILON * scale).max(Scalar::from_bits(1));
            if !delta.is_finite() || !attached.is_finite() || (attached - endpoint).abs() > rounding
            {
                return Err(MotionError::NonFiniteCoordinate { index });
            }
        }
        Ok(Self {
            start,
            target,
            local_displacement: Some(Arc::from(displacement)),
        })
    }

    /**
     * Borrow the authoritative local displacement when endpoint rounding
     * makes the stored endpoint difference an inaccurate direction.
     */
    pub(super) fn local_displacement(&self) -> Option<&[Scalar]> {
        self.local_displacement.as_deref()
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
     * Borrow the authoritative displacement retained for a trimmed segment.
     */
    fn local_displacement(&self) -> Option<&[Scalar]> {
        self.local_displacement()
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
            _ if let Some(displacement) = &self.local_displacement => {
                for ((&start, &delta), (index, coordinate)) in start
                    .iter()
                    .zip(displacement.iter())
                    .zip(output.iter_mut().enumerate())
                {
                    *coordinate = delta.mul_add(progress, start);
                    if !coordinate.is_finite() {
                        return Err(MotionError::NonFiniteCoordinate { index });
                    }
                }
            }
            _ => {
                for ((&start, &target), coordinate) in start.iter().zip(target).zip(output) {
                    *coordinate = interpolate_component(start, target, progress)?;
                }
            }
        }
        Ok(())
    }
}
