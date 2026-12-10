use boundless_math::{Scalar, Transform3, UnitQuaternion, Vector3};

use super::{JointModel, TangentKind, require_length};
use crate::KinematicsError;

/// Two ordered rotations with the second axis expressed in the intermediate frame.
#[derive(Clone, Copy, Debug)]
pub struct UniversalJoint {
    axis_1: Vector3,
    axis_2: Vector3,
}

impl UniversalJoint {
    /**
     * Normalize both axes and reject parallel or anti-parallel pairs.
     */
    pub fn new(axis_1: Vector3, axis_2: Vector3) -> Result<Self, KinematicsError> {
        let axis_1 = axis_1.normalized()?;
        let axis_2 = axis_2.normalized()?;
        if axis_1.dot(&axis_2)?.abs() > 1.0 - 1e-9 {
            return Err(KinematicsError::InvalidJointAxis {
                reason: "universal joint axes must not be parallel".to_owned(),
            });
        }
        Ok(Self { axis_1, axis_2 })
    }

    /**
     * Return the first rotation axis.
     */
    pub const fn axis_1(&self) -> Vector3 {
        self.axis_1
    }

    /**
     * Return the second rotation axis in the intermediate frame.
     */
    pub const fn axis_2(&self) -> Vector3 {
        self.axis_2
    }
}

impl JointModel for UniversalJoint {
    /**
     * Return two ordered position coordinates.
     */
    fn position_dimension(&self) -> usize {
        2
    }

    /**
     * Return two tangent coordinates.
     */
    fn tangent_dimension(&self) -> usize {
        2
    }

    /**
     * The neutral configuration is two zero angles.
     */
    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        if output.len() != 2 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 2,
                actual: output.len(),
            });
        }
        output.fill(0.0);
        Ok(())
    }

    /**
     * Accept two finite, unwrapped angles.
     */
    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError> {
        require_length(configuration, 2)
    }

    /**
     * Evaluate `R(axis_1, q1) * R(axis_2, q2)` in the documented order.
     */
    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        self.validate(configuration)?;
        let first = UnitQuaternion::from_axis_angle(self.axis_1, configuration[0])?;
        let second = UnitQuaternion::from_axis_angle(self.axis_2, configuration[1])?;
        Ok(Transform3::from_rotation(first.compose(&second)?))
    }

    /**
     * Integrate both coordinates additively.
     */
    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(configuration)?;
        require_length(increment, 2)?;
        if output.len() != 2 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 2,
                actual: output.len(),
            });
        }
        for coordinate in 0..2 {
            let value = configuration[coordinate] + increment[coordinate];
            if !value.is_finite() {
                return Err(KinematicsError::NumericalFailure {
                    reason: "universal integration overflowed".to_owned(),
                });
            }
            output[coordinate] = value;
        }
        Ok(())
    }

    /**
     * Differentiate both coordinates additively.
     */
    fn difference(
        &self,
        from: &[Scalar],
        to: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(from)?;
        self.validate(to)?;
        if output.len() != 2 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 2,
                actual: output.len(),
            });
        }
        for coordinate in 0..2 {
            let value = to[coordinate] - from[coordinate];
            if !value.is_finite() {
                return Err(KinematicsError::NumericalFailure {
                    reason: "universal difference overflowed".to_owned(),
                });
            }
            output[coordinate] = value;
        }
        Ok(())
    }

    /**
     * Both universal coordinates are angular.
     */
    fn tangent_kind(&self, _index: usize) -> TangentKind {
        TangentKind::Angular
    }
}
