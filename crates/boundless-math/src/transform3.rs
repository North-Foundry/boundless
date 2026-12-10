use crate::{MathError, Scalar, Tolerance, UnitQuaternion, Vector3};

/**
 * A rigid transformation `T_A_B` mapping coordinates from frame B into frame A.
 *
 * The transformation is stored as a rotation followed by a translation:
 * `point_A = R_A_B * point_B + p_A_B`.
 */
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform3 {
    rotation: UnitQuaternion,
    translation: Vector3,
}

impl Transform3 {
    /**
     * Create a transformation from a validated rotation and finite translation.
     */
    pub const fn from_parts(rotation: UnitQuaternion, translation: Vector3) -> Self {
        Self {
            rotation,
            translation,
        }
    }

    /**
     * Return the identity transformation.
     */
    pub const fn identity() -> Self {
        Self {
            rotation: UnitQuaternion::identity(),
            translation: Vector3::zero(),
        }
    }

    /**
     * Create a pure translation.
     */
    pub fn from_translation(x: Scalar, y: Scalar, z: Scalar) -> Result<Self, MathError> {
        Ok(Self::from_parts(
            UnitQuaternion::identity(),
            Vector3::new(x, y, z)?,
        ))
    }

    /**
     * Create a pure rotation.
     */
    pub const fn from_rotation(rotation: UnitQuaternion) -> Self {
        Self::from_parts(rotation, Vector3::zero())
    }

    /**
     * Return the rotation component.
     */
    pub const fn rotation(&self) -> UnitQuaternion {
        self.rotation
    }

    /**
     * Return the translation component.
     */
    pub const fn translation(&self) -> Vector3 {
        self.translation
    }

    /**
     * Compose transformations: `self * other` maps through `other` first and
     * then through `self`.
     */
    pub fn compose(&self, other: &Self) -> Result<Self, MathError> {
        let rotation = self.rotation.compose(&other.rotation)?;
        let translated = self.rotation.rotate_vector(&other.translation)?;
        let translation = self.translation.add(&translated)?;
        Ok(Self::from_parts(rotation, translation))
    }

    /**
     * Invert the transformation without allocating.
     */
    pub fn inverse(&self) -> Result<Self, MathError> {
        let rotation = self.rotation.inverse();
        let translated = rotation.rotate_vector(&self.translation)?;
        Ok(Self::from_parts(rotation, translated.negate()))
    }

    /**
     * Transform an affine point as `R * point + p`.
     */
    pub fn transform_point(&self, point: Vector3) -> Result<Vector3, MathError> {
        self.rotation.rotate_vector(&point)?.add(&self.translation)
    }

    /**
     * Transform a direction using rotation only.
     */
    pub fn transform_direction(&self, direction: Vector3) -> Result<Vector3, MathError> {
        self.rotation.rotate_vector(&direction)
    }

    /**
     * Compare translations and rotations with independent tolerances.
     */
    pub fn approximately_equals(
        &self,
        other: &Self,
        linear_tolerance: Tolerance,
        angular_tolerance: Scalar,
    ) -> bool {
        self.translation
            .approximately_equals(&other.translation, linear_tolerance)
            && self
                .rotation
                .approximately_equals(&other.rotation, angular_tolerance)
    }
}
