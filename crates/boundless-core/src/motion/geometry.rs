use super::path::sample_checked;
use crate::{AxisSpace, LinearPath, MotionError, Path, PathLength, PlanningError, Position};
use boundless_math::Scalar;
use std::sync::Arc;

/// Signed coordinate derivatives with respect to normalized arc length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathDerivatives {
    pub first: Scalar,
    pub second: Scalar,
    pub third: Option<Scalar>,
}

/// Conservative whole-interval upper bounds on absolute coordinate derivatives.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DerivativeBounds {
    pub first: Scalar,
    pub second: Scalar,
}

/// A regular curve with progress equal to distance divided by total distance.
/// Implementers certify the parameterization, one-sided endpoint derivatives,
/// and global bounds. Sampling alone cannot establish those guarantees.
/// Default measurement uses Cartesian millimeters. Custom metrics must
/// explicitly accept the curve and preserve its normalized parameterization.
pub trait ArcLengthPath: Path + std::fmt::Debug + Send + Sync {
    /**
     * Return the positive physical distance traveled on the full curve.
     */
    fn length(&self) -> PathLength;

    /**
     * Evaluate one coordinate's derivatives in axis-space order.
     */
    fn derivatives(&self, progress: Scalar, axis: usize) -> Result<PathDerivatives, MotionError>;

    /**
     * Bound one coordinate over the entire closed progress interval.
     */
    fn bounds(&self, axis: usize) -> Result<DerivativeBounds, MotionError>;
}

/// Owned planning geometry. Keep the existing affine fast path and share
/// immutable curves between the geometric plan and its timed movements.
#[derive(Clone, Debug)]
pub struct Geometry(Representation);

#[derive(Clone, Debug)]
enum Representation {
    Line(LinearPath),
    Curve(Arc<dyn ArcLengthPath>, Position, Position),
}

impl From<LinearPath> for Geometry {
    /**
     * Retain a line without resampling or allocating a trait object.
     */
    fn from(path: LinearPath) -> Self {
        Self(Representation::Line(path))
    }
}

impl Geometry {
    /**
     * Preserve the compact line representation and direct sampling during
     * execution. Curves keep the adapter exposing their differential contract.
     */
    pub(super) fn into_path(self) -> Box<dyn Path> {
        match self.0 {
            Representation::Line(line) => line.into_path(),
            Representation::Curve(..) => Box::new(self),
        }
    }

    /**
     * Capture both endpoints once and reject incomplete or invalid samples.
     */
    pub fn from_curve(path: impl ArcLengthPath + 'static) -> Result<Self, PlanningError> {
        if path.length().value() == 0.0 {
            return Err(PlanningError::ZeroLength);
        }
        let endpoint = |progress| -> Result<Position, MotionError> {
            let mut values = vec![0.0; path.axis_space().dimension()];
            sample_checked(&path, progress, &mut values)?;
            Ok(path.axis_space().position(values)?)
        };
        let start = endpoint(0.0)?;
        let target = endpoint(1.0)?;
        Ok(Self(Representation::Curve(Arc::new(path), start, target)))
    }

    /**
     * Borrow the exact start and target in travel order.
     */
    pub fn endpoints(&self) -> (&Position, &Position) {
        match &self.0 {
            Representation::Line(line) => line.endpoints(),
            Representation::Curve(_, start, target) => (start, target),
        }
    }

    /**
     * Access the specialized affine representation, when present.
     */
    pub fn linear(&self) -> Option<&LinearPath> {
        match &self.0 {
            Representation::Line(line) => Some(line),
            _ => None,
        }
    }

    /**
     * Access the curve's certified differential geometry, when present.
     */
    pub fn curve(&self) -> Option<&dyn ArcLengthPath> {
        match &self.0 {
            Representation::Curve(path, ..) => Some(path.as_ref()),
            _ => None,
        }
    }
}

impl Path for Geometry {
    /**
     * Return immutable axis definitions.
     */
    fn axis_space(&self) -> &AxisSpace {
        self.endpoints().0.axis_space()
    }

    /**
     * Only the specialized line admits displacement-based projection.
     */
    fn has_linear_progress(&self) -> bool {
        self.linear().is_some()
    }

    /**
     * Preserve an authoritative local affine displacement on trimmed lines.
     */
    fn local_displacement(&self) -> Option<&[Scalar]> {
        self.linear()?.local_displacement()
    }

    /**
     * Expose derivative information to timed interpolation.
     */
    fn arc_length_path(&self) -> Option<&dyn ArcLengthPath> {
        self.curve()
    }

    /**
     * Evaluate the stored geometry directly into the caller's buffer.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        match &self.0 {
            Representation::Line(line) => line.sample(progress, output),
            Representation::Curve(path, ..) => path.sample(progress, output),
        }
    }
}
