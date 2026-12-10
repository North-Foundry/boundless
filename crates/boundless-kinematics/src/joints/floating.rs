use boundless_math::{Scalar, Transform3, UnitQuaternion, Vector3};

use super::{JointModel, TangentKind, require_length};
use crate::KinematicsError;

/**
 * A product-manifold floating joint with additive translation and right-local
 * quaternion rotation update semantics.
 */
#[derive(Clone, Copy, Debug, Default)]
pub struct FloatingJoint;

impl FloatingJoint {
    /**
     * Construct a floating joint.
     */
    pub const fn new() -> Self {
        Self
    }
}

impl JointModel for FloatingJoint {
    /**
     * Return `[x, y, z, qw, qx, qy, qz]` position coordinates.
     */
    fn position_dimension(&self) -> usize {
        7
    }

    /**
     * Return `[dx, dy, dz, rx, ry, rz]` tangent coordinates.
     */
    fn tangent_dimension(&self) -> usize {
        6
    }

    /**
     * The neutral configuration is zero translation and identity rotation.
     */
    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        if output.len() != 7 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 7,
                actual: output.len(),
            });
        }
        output.copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]);
        Ok(())
    }

    /**
     * Require a finite translation and finite unit quaternion.
     */
    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError> {
        require_length(configuration, 7)?;
        UnitQuaternion::from_unit_components([
            configuration[3],
            configuration[4],
            configuration[5],
            configuration[6],
        ])?;
        Ok(())
    }

    /**
     * Evaluate the product of translation and quaternion rotation.
     */
    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        self.validate(configuration)?;
        let translation =
            Vector3::from_array([configuration[0], configuration[1], configuration[2]])?;
        let rotation = UnitQuaternion::from_unit_components([
            configuration[3],
            configuration[4],
            configuration[5],
            configuration[6],
        ])?;
        Ok(Transform3::from_parts(rotation, translation))
    }

    /**
     * Integrate additive neutral-frame translation and a right-local rotation increment.
     */
    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(configuration)?;
        require_length(increment, 6)?;
        if output.len() != 7 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 7,
                actual: output.len(),
            });
        }
        let translation =
            Vector3::from_array([configuration[0], configuration[1], configuration[2]])?.add(
                &Vector3::from_array([increment[0], increment[1], increment[2]])?,
            )?;
        let rotation = UnitQuaternion::from_unit_components([
            configuration[3],
            configuration[4],
            configuration[5],
            configuration[6],
        ])?
        .compose(&UnitQuaternion::exp(Vector3::from_array([
            increment[3],
            increment[4],
            increment[5],
        ])?)?)?;
        output[0] = translation.x();
        output[1] = translation.y();
        output[2] = translation.z();
        output[3..].copy_from_slice(&rotation.components());
        Ok(())
    }

    /**
     * Differentiate translation additively and rotation with a shortest log map.
     */
    fn difference(
        &self,
        from: &[Scalar],
        to: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(from)?;
        self.validate(to)?;
        if output.len() != 6 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 6,
                actual: output.len(),
            });
        }
        let translation = Vector3::from_array([to[0], to[1], to[2]])?
            .subtract(&Vector3::from_array([from[0], from[1], from[2]])?)?;
        let from_rotation =
            UnitQuaternion::from_unit_components([from[3], from[4], from[5], from[6]])?;
        let to_rotation = UnitQuaternion::from_unit_components([to[3], to[4], to[5], to[6]])?;
        let rotation = from_rotation.inverse().compose(&to_rotation)?.log()?;
        output[0] = translation.x();
        output[1] = translation.y();
        output[2] = translation.z();
        output[3] = rotation.x();
        output[4] = rotation.y();
        output[5] = rotation.z();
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
     * The first three tangent coordinates are translations and the last three
     * are rotations.
     */
    fn tangent_kind(&self, index: usize) -> TangentKind {
        if index < 3 {
            TangentKind::Linear
        } else {
            TangentKind::Angular
        }
    }
}
