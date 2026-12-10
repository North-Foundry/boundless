use boundless_math::{Scalar, Transform3, UnitQuaternion, Vector3};

use super::{JointModel, TangentKind, require_length};
use crate::KinematicsError;

/**
 * A spherical orientation joint configured by a unit quaternion and integrated
 * with a right-local rotation increment.
 */
#[derive(Clone, Copy, Debug, Default)]
pub struct SphericalJoint;

impl SphericalJoint {
    /**
     * Construct a spherical joint.
     */
    pub const fn new() -> Self {
        Self
    }
}

impl JointModel for SphericalJoint {
    /**
     * Return four position coordinates `[w, x, y, z]`.
     */
    fn position_dimension(&self) -> usize {
        4
    }

    /**
     * Return three tangent rotation coordinates.
     */
    fn tangent_dimension(&self) -> usize {
        3
    }

    /**
     * The neutral orientation is the identity quaternion.
     */
    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        if output.len() != 4 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 4,
                actual: output.len(),
            });
        }
        output.copy_from_slice(&[1.0, 0.0, 0.0, 0.0]);
        Ok(())
    }

    /**
     * Require a finite unit quaternion within 1e-9 of unit norm.
     */
    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError> {
        require_length(configuration, 4)?;
        UnitQuaternion::from_unit_components([
            configuration[0],
            configuration[1],
            configuration[2],
            configuration[3],
        ])?;
        Ok(())
    }

    /**
     * Evaluate the quaternion orientation as a pure rotation.
     */
    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        self.validate(configuration)?;
        Ok(Transform3::from_rotation(
            UnitQuaternion::from_unit_components([
                configuration[0],
                configuration[1],
                configuration[2],
                configuration[3],
            ])?,
        ))
    }

    /**
     * Integrate with `q_next = q * exp(delta)` in the right-local frame.
     */
    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(configuration)?;
        require_length(increment, 3)?;
        if output.len() != 4 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 4,
                actual: output.len(),
            });
        }
        let current = UnitQuaternion::from_unit_components([
            configuration[0],
            configuration[1],
            configuration[2],
            configuration[3],
        ])?;
        let delta = Vector3::from_array([increment[0], increment[1], increment[2]])?;
        let next = current.compose(&UnitQuaternion::exp(delta)?)?;
        output.copy_from_slice(&next.components());
        Ok(())
    }

    /**
     * Compute `log(inverse(q_from) * q_to)` as a shortest-rotation increment.
     */
    fn difference(
        &self,
        from: &[Scalar],
        to: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(from)?;
        self.validate(to)?;
        if output.len() != 3 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 3,
                actual: output.len(),
            });
        }
        let from = UnitQuaternion::from_unit_components([from[0], from[1], from[2], from[3]])?;
        let to = UnitQuaternion::from_unit_components([to[0], to[1], to[2], to[3]])?;
        let delta = from.inverse().compose(&to)?.log()?;
        output.copy_from_slice(delta.as_array());
        Ok(())
    }

    /**
     * Quaternion component bounds are not physical joint limits.
     */
    fn supports_joint_limits(&self) -> bool {
        false
    }

    /**
     * Quaternion components are not independently selectable task coordinates.
     */
    fn supports_scalar_coordinate_selection(&self) -> bool {
        false
    }

    /**
     * All spherical tangent coordinates are angular.
     */
    fn tangent_kind(&self, _index: usize) -> TangentKind {
        TangentKind::Angular
    }

    /**
     * Right-local rotation increments have identity angular body twists.
     */
    fn tangent_derivative(
        &self,
        configuration: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<bool, KinematicsError> {
        self.validate(configuration)?;
        if output.len() != 18 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 18,
                actual: output.len(),
            });
        }
        output.fill(0.0);
        for index in 0..3 {
            output[index * 6 + index] = 1.0;
        }
        Ok(true)
    }
}
