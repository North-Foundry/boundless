use boundless_math::{Scalar, Transform3, UnitQuaternion, Vector3};

use super::{JointModel, TangentKind, require_length};
use crate::KinematicsError;

/// A one-dimensional rotation around a normalized axis, stored in radians.
#[derive(Clone, Copy, Debug)]
pub struct RevoluteJoint {
    axis: Vector3,
}

impl RevoluteJoint {
    /**
     * Normalize and store the rotation axis. Reject a zero or non-finite axis.
     */
    pub fn new(axis: Vector3) -> Result<Self, KinematicsError> {
        Ok(Self {
            axis: axis.normalized()?,
        })
    }

    /**
     * Return the normalized rotation axis.
     */
    pub const fn axis(&self) -> Vector3 {
        self.axis
    }
}

impl JointModel for RevoluteJoint {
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
     * The neutral configuration is zero radians.
     */
    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        if output.len() != 1 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 1,
                actual: output.len(),
            });
        }
        output[0] = 0.0;
        Ok(())
    }

    /**
     * Accept one finite, unwrapped angle.
     */
    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError> {
        require_length(configuration, 1)
    }

    /**
     * Evaluate a rotation around the stored axis in radians.
     */
    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        self.validate(configuration)?;
        Ok(Transform3::from_rotation(UnitQuaternion::from_axis_angle(
            self.axis,
            configuration[0],
        )?))
    }

    /**
     * Integrate additively without wrapping the stored angle.
     */
    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(configuration)?;
        require_length(increment, 1)?;
        if output.len() != 1 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 1,
                actual: output.len(),
            });
        }
        let value = configuration[0] + increment[0];
        if !value.is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "revolute integration overflowed".to_owned(),
            });
        }
        output[0] = value;
        Ok(())
    }

    /**
     * Differentiate additively without wrapping the stored angle.
     */
    fn difference(
        &self,
        from: &[Scalar],
        to: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(from)?;
        self.validate(to)?;
        if output.len() != 1 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 1,
                actual: output.len(),
            });
        }
        let value = to[0] - from[0];
        if !value.is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "revolute difference overflowed".to_owned(),
            });
        }
        output[0] = value;
        Ok(())
    }

    /**
     * Revolute rotations are angle-like tangent coordinates.
     */
    fn tangent_kind(&self, _index: usize) -> TangentKind {
        TangentKind::Angular
    }

    /**
     * The body twist of a revolute joint is constant angular velocity.
     */
    fn tangent_derivative(
        &self,
        configuration: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<bool, KinematicsError> {
        self.validate(configuration)?;
        if output.len() != 6 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 6,
                actual: output.len(),
            });
        }
        output[0] = self.axis.x();
        output[1] = self.axis.y();
        output[2] = self.axis.z();
        output[3..].fill(0.0);
        Ok(true)
    }
}
