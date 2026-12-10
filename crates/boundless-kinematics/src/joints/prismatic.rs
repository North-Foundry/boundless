use boundless_math::{Scalar, Transform3, Vector3};

use super::{JointModel, TangentKind, require_length};
use crate::KinematicsError;

/// A one-dimensional translation along a normalized axis.
#[derive(Clone, Copy, Debug)]
pub struct PrismaticJoint {
    axis: Vector3,
}

impl PrismaticJoint {
    /**
     * Normalize and store the translation axis. Reject a zero or non-finite axis.
     */
    pub fn new(axis: Vector3) -> Result<Self, KinematicsError> {
        Ok(Self {
            axis: axis.normalized()?,
        })
    }

    /**
     * Return the normalized translation axis.
     */
    pub const fn axis(&self) -> Vector3 {
        self.axis
    }
}

impl JointModel for PrismaticJoint {
    /**
     * Return one position coordinate.
     */
    fn position_dimension(&self) -> usize {
        1
    }

    /**
     * Return one tangent coordinate.
     */
    fn tangent_dimension(&self) -> usize {
        1
    }

    /**
     * The neutral configuration is zero displacement.
     */
    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        require_output(output, 1)?;
        output[0] = 0.0;
        Ok(())
    }

    /**
     * Accept one finite coordinate.
     */
    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError> {
        require_length(configuration, 1)
    }

    /**
     * Evaluate a pure translation along the stored axis.
     */
    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        self.validate(configuration)?;
        Ok(Transform3::from_parts(
            boundless_math::UnitQuaternion::identity(),
            self.axis.scale(configuration[0])?,
        ))
    }

    /**
     * Integrate additively in the single prismatic coordinate.
     */
    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(configuration)?;
        require_length(increment, 1)?;
        require_output(output, 1)?;
        let value = configuration[0] + increment[0];
        if !value.is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "prismatic integration overflowed".to_owned(),
            });
        }
        output[0] = value;
        Ok(())
    }

    /**
     * Differentiate additively in the single prismatic coordinate.
     */
    fn difference(
        &self,
        from: &[Scalar],
        to: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(from)?;
        self.validate(to)?;
        require_output(output, 1)?;
        let value = to[0] - from[0];
        if !value.is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "prismatic difference overflowed".to_owned(),
            });
        }
        output[0] = value;
        Ok(())
    }

    /**
     * Prismatic translations are length-like tangent coordinates.
     */
    fn tangent_kind(&self, _index: usize) -> TangentKind {
        TangentKind::Linear
    }

    /**
     * The body twist of a prismatic joint is constant translational velocity.
     */
    fn tangent_derivative(
        &self,
        configuration: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<bool, KinematicsError> {
        self.validate(configuration)?;
        require_output(output, 6)?;
        output[..3].fill(0.0);
        output[3] = self.axis.x();
        output[4] = self.axis.y();
        output[5] = self.axis.z();
        Ok(true)
    }
}

/**
 * Require exact output storage length.
 */
fn require_output(output: &[Scalar], expected: usize) -> Result<(), KinematicsError> {
    if output.len() != expected {
        return Err(KinematicsError::DimensionMismatch {
            expected,
            actual: output.len(),
        });
    }
    Ok(())
}
