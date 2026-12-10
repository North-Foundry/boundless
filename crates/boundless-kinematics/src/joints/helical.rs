use boundless_math::{Scalar, Transform3, UnitQuaternion, Vector3};

use super::{JointModel, TangentKind, require_length};
use crate::KinematicsError;

/// Coupled rotation and translation around a normalized axis.
#[derive(Clone, Copy, Debug)]
pub struct HelicalJoint {
    axis: Vector3,
    pitch_per_radian: Scalar,
}

impl HelicalJoint {
    /**
     * Normalize the axis and store the finite translation per radian.
     */
    pub fn new(axis: Vector3, pitch_per_radian: Scalar) -> Result<Self, KinematicsError> {
        if !pitch_per_radian.is_finite() {
            return Err(KinematicsError::InvalidJointAxis {
                reason: "helical pitch must be finite".to_owned(),
            });
        }
        Ok(Self {
            axis: axis.normalized()?,
            pitch_per_radian,
        })
    }

    /**
     * Return the normalized screw axis.
     */
    pub const fn axis(&self) -> Vector3 {
        self.axis
    }

    /**
     * Return translation per radian of rotation.
     */
    pub const fn pitch_per_radian(&self) -> Scalar {
        self.pitch_per_radian
    }
}

impl JointModel for HelicalJoint {
    /**
     * Return one position coordinate, an angle in radians.
     */
    fn position_dimension(&self) -> usize {
        1
    }

    /**
     * Return one tangent coordinate, an angle in radians.
     */
    fn tangent_dimension(&self) -> usize {
        1
    }

    /**
     * The neutral configuration is zero rotation and translation.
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
     * Evaluate coupled rotation and translation at the stored pitch.
     */
    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        self.validate(configuration)?;
        let angle = configuration[0];
        let rotation = UnitQuaternion::from_axis_angle(self.axis, angle)?;
        let translation = self.axis.scale(self.pitch_per_radian * angle)?;
        Ok(Transform3::from_parts(rotation, translation))
    }

    /**
     * Integrate additively without wrapping the helical coordinate.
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
                reason: "helical integration overflowed".to_owned(),
            });
        }
        output[0] = value;
        Ok(())
    }

    /**
     * Differentiate additively without wrapping the helical coordinate.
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
                reason: "helical difference overflowed".to_owned(),
            });
        }
        output[0] = value;
        Ok(())
    }

    /**
     * Helical coordinates are angular tangent coordinates.
     */
    fn tangent_kind(&self, _index: usize) -> TangentKind {
        TangentKind::Angular
    }

    /**
     * The body twist combines axis rotation with pitch-coupled translation.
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
        output[3] = self.axis.x() * self.pitch_per_radian;
        output[4] = self.axis.y() * self.pitch_per_radian;
        output[5] = self.axis.z() * self.pitch_per_radian;
        Ok(true)
    }
}
