use boundless_math::{Scalar, Transform3, UnitQuaternion, Vector3};

use super::{JointModel, TangentKind, require_length};
use crate::KinematicsError;

/** Tolerance for accepting a configured orthonormal planar basis. */
const BASIS_TOLERANCE: Scalar = 1e-9;

/// A planar translation in a validated orthonormal basis and an unwrapped rotation.
#[derive(Clone, Copy, Debug)]
pub struct PlanarJoint {
    axis_u: Vector3,
    axis_v: Vector3,
    normal: Vector3,
}

impl PlanarJoint {
    /**
     * Validate and store an orthonormal in-plane basis. Both axes must be unit
     * length and perpendicular within 1e-9.
     */
    pub fn new(axis_u: Vector3, axis_v: Vector3) -> Result<Self, KinematicsError> {
        if (axis_u.norm()? - 1.0).abs() > BASIS_TOLERANCE
            || (axis_v.norm()? - 1.0).abs() > BASIS_TOLERANCE
            || axis_u.dot(&axis_v)?.abs() > BASIS_TOLERANCE
        {
            return Err(KinematicsError::InvalidJointAxis {
                reason: "planar basis axes must be orthonormal".to_owned(),
            });
        }
        let normal = axis_u.cross(&axis_v)?.normalized()?;
        Ok(Self {
            axis_u,
            axis_v,
            normal,
        })
    }

    /**
     * Return the first in-plane axis.
     */
    pub const fn axis_u(&self) -> Vector3 {
        self.axis_u
    }

    /**
     * Return the second in-plane axis.
     */
    pub const fn axis_v(&self) -> Vector3 {
        self.axis_v
    }

    /**
     * Return the right-handed plane normal.
     */
    pub const fn normal(&self) -> Vector3 {
        self.normal
    }
}

impl JointModel for PlanarJoint {
    /**
     * Return `[u, v, theta]` position coordinates.
     */
    fn position_dimension(&self) -> usize {
        3
    }

    /**
     * Return `[du, dv, dtheta]` tangent coordinates.
     */
    fn tangent_dimension(&self) -> usize {
        3
    }

    /**
     * The neutral configuration is zero translation and rotation.
     */
    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        if output.len() != 3 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 3,
                actual: output.len(),
            });
        }
        output.fill(0.0);
        Ok(())
    }

    /**
     * Accept three finite, unwrapped coordinates.
     */
    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError> {
        require_length(configuration, 3)
    }

    /**
     * Evaluate the planar translation and rotation in the configured basis.
     */
    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        self.validate(configuration)?;
        let translation = self
            .axis_u
            .scale(configuration[0])?
            .add(&self.axis_v.scale(configuration[1])?)?;
        let rotation = UnitQuaternion::from_axis_angle(self.normal, configuration[2])?;
        Ok(Transform3::from_parts(rotation, translation))
    }

    /**
     * Integrate all three coordinates additively.
     */
    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(configuration)?;
        require_length(increment, 3)?;
        if output.len() != 3 {
            return Err(KinematicsError::DimensionMismatch {
                expected: 3,
                actual: output.len(),
            });
        }
        for coordinate in 0..3 {
            let value = configuration[coordinate] + increment[coordinate];
            if !value.is_finite() {
                return Err(KinematicsError::NumericalFailure {
                    reason: "planar integration overflowed".to_owned(),
                });
            }
            output[coordinate] = value;
        }
        Ok(())
    }

    /**
     * Differentiate all three coordinates additively.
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
        for coordinate in 0..3 {
            let value = to[coordinate] - from[coordinate];
            if !value.is_finite() {
                return Err(KinematicsError::NumericalFailure {
                    reason: "planar difference overflowed".to_owned(),
                });
            }
            output[coordinate] = value;
        }
        Ok(())
    }

    /**
     * Planar translations are length-like and the rotation is angle-like.
     */
    fn tangent_kind(&self, index: usize) -> TangentKind {
        if index == 2 {
            TangentKind::Angular
        } else {
            TangentKind::Linear
        }
    }

    /**
     * Provide constant body twists for the two translations and the normal rotation.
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
        for (segment, axis) in [(0, self.axis_u), (6, self.axis_v), (12, self.normal)] {
            if segment == 12 {
                output[segment] = axis.x();
                output[segment + 1] = axis.y();
                output[segment + 2] = axis.z();
            } else {
                output[segment + 3] = axis.x();
                output[segment + 4] = axis.y();
                output[segment + 5] = axis.z();
            }
        }
        Ok(true)
    }
}
