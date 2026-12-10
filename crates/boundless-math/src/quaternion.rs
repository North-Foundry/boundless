use crate::{MathError, Matrix3, Scalar, Vector3};

/** Tolerance used when validating externally supplied unit components. */
const UNIT_TOLERANCE: Scalar = 1e-9;

/** Threshold below which the exponential and logarithmic maps use first-order forms. */
const SMALL_ANGLE: Scalar = 1e-12;

/// A validated unit quaternion in [w, x, y, z] order using Hamilton multiplication.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnitQuaternion {
    components: [Scalar; 4],
}

impl UnitQuaternion {
    /**
     * Normalize finite components into a unit quaternion. Reject a zero or
     * non-finite quaternion.
     */
    pub fn new(w: Scalar, x: Scalar, y: Scalar, z: Scalar) -> Result<Self, MathError> {
        Self::from_components([w, x, y, z])
    }

    /**
     * Normalize finite components into a unit quaternion.
     */
    pub fn from_components(components: [Scalar; 4]) -> Result<Self, MathError> {
        validate_finite(&components)?;
        let maximum = maximum_magnitude(&components);
        if maximum == 0.0 {
            return Err(MathError::InvalidQuaternion);
        }
        let scaled_norm = scaled_norm(&components, maximum);
        Ok(Self {
            components: components.map(|component| (component / maximum) / scaled_norm),
        })
    }

    /**
     * Build a rotation from unit components that are already normalized.
     * Reject components whose norm differs from one by more than 1e-9.
     */
    pub fn from_unit_components(components: [Scalar; 4]) -> Result<Self, MathError> {
        validate_finite(&components)?;
        let maximum = maximum_magnitude(&components);
        if maximum == 0.0 {
            return Err(MathError::InvalidQuaternion);
        }
        let norm = maximum * scaled_norm(&components, maximum);
        if !norm.is_finite() || (norm - 1.0).abs() > UNIT_TOLERANCE {
            return Err(MathError::InvalidQuaternion);
        }
        Ok(Self { components })
    }

    /**
     * Return the identity rotation.
     */
    pub const fn identity() -> Self {
        Self {
            components: [1.0, 0.0, 0.0, 0.0],
        }
    }

    /**
     * Construct a rotation from a normalized axis and an angle in radians.
     */
    pub fn from_axis_angle(axis: Vector3, angle: Scalar) -> Result<Self, MathError> {
        if !angle.is_finite() {
            return Err(MathError::NonFiniteInput);
        }
        let axis = axis.normalized()?;
        let half = angle * 0.5;
        let sine = half.sin();
        Self::from_components([
            half.cos(),
            axis.x() * sine,
            axis.y() * sine,
            axis.z() * sine,
        ])
    }

    /**
     * Return the four validated components in [w, x, y, z] order.
     */
    pub const fn components(&self) -> [Scalar; 4] {
        self.components
    }

    /**
     * Return the scalar component.
     */
    pub const fn w(&self) -> Scalar {
        self.components[0]
    }

    /**
     * Return the first vector component.
     */
    pub const fn x(&self) -> Scalar {
        self.components[1]
    }

    /**
     * Return the second vector component.
     */
    pub const fn y(&self) -> Scalar {
        self.components[2]
    }

    /**
     * Return the third vector component.
     */
    pub const fn z(&self) -> Scalar {
        self.components[3]
    }

    /**
     * Compose two rotations using Hamilton multiplication. This represents
     * applying `other` first and then `self` when rotation vectors are used
     * on the right of the composed quaternion.
     */
    pub fn compose(&self, other: &Self) -> Result<Self, MathError> {
        let [aw, ax, ay, az] = self.components;
        let [bw, bx, by, bz] = other.components;
        let product = [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ];
        Self::from_components(product)
    }

    /**
     * Return the inverse rotation, which is the conjugate for a unit quaternion.
     */
    pub const fn inverse(&self) -> Self {
        Self {
            components: [
                self.components[0],
                -self.components[1],
                -self.components[2],
                -self.components[3],
            ],
        }
    }

    /**
     * Rotate a vector using the unit quaternion rotation formula.
     */
    pub fn rotate_vector(&self, vector: &Vector3) -> Result<Vector3, MathError> {
        let u = Vector3::new(self.x(), self.y(), self.z())?;
        let twice_cross = u.cross(vector)?.scale(2.0)?;
        let correction = u.cross(&twice_cross)?;
        let weighted = twice_cross.scale(self.w())?;
        vector.add(&weighted)?.add(&correction)
    }

    /**
     * Map a rotation vector (axis times angle in radians) to a rotation.
     */
    pub fn exp(rotation_vector: Vector3) -> Result<Self, MathError> {
        let angle = rotation_vector.norm()?;
        if angle == 0.0 {
            return Ok(Self::identity());
        }
        if angle < SMALL_ANGLE {
            let half = rotation_vector.scale(0.5)?;
            return Self::from_components([1.0, half.x(), half.y(), half.z()]);
        }
        let axis = rotation_vector.scale(1.0 / angle)?;
        Self::from_axis_angle(axis, angle)
    }

    /**
     * Map a rotation to a shortest-rotation vector. The result has a norm in
     * [0, PI]. At exactly PI, the rotation sign is canonicalized so the first
     * nonzero vector component is positive; this selects one of the two
     * equivalent quaternion signs deterministically.
     */
    pub fn log(&self) -> Result<Vector3, MathError> {
        let canonical = self.canonical_components();
        let w = canonical[0];
        let vector = Vector3::new(canonical[1], canonical[2], canonical[3])?;
        let sine = vector.norm()?;
        if sine < SMALL_ANGLE {
            return vector.scale(2.0);
        }
        let angle = 2.0 * sine.atan2(w);
        let axis = vector.scale(1.0 / sine)?;
        axis.scale(angle)
    }

    /**
     * Compare two orientations by shortest angular distance. The pair `q` and
     * `-q` compare equal regardless of component sign.
     */
    pub fn approximately_equals(&self, other: &Self, angular_tolerance: Scalar) -> bool {
        if !angular_tolerance.is_finite() || angular_tolerance < 0.0 {
            return false;
        }
        let Ok(relative) = self.inverse().compose(other) else {
            return false;
        };
        match relative.log() {
            Ok(rotation) => rotation
                .norm()
                .is_ok_and(|angle| angle <= angular_tolerance),
            Err(_) => false,
        }
    }

    /**
     * Return the equivalent rotation matrix.
     */
    pub fn to_matrix3(&self) -> Matrix3 {
        let [w, x, y, z] = self.components;
        Matrix3::from_finite_rows([
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - w * z),
                2.0 * (x * z + w * y),
            ],
            [
                2.0 * (x * y + w * z),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - w * x),
            ],
            [
                2.0 * (x * z - w * y),
                2.0 * (y * z + w * x),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ])
    }

    /**
     * Choose the representative whose scalar component is nonnegative, with a
     * deterministic tie-break at exactly PI.
     */
    fn canonical_components(&self) -> [Scalar; 4] {
        let components = self.components;
        let needs_negation = components[0] < 0.0
            || (components[0] == 0.0
                && (components[1] < 0.0
                    || (components[1] == 0.0
                        && (components[2] < 0.0
                            || (components[2] == 0.0 && components[3] < 0.0)))));
        if needs_negation {
            components.map(|component| -component)
        } else {
            components
        }
    }
}

/**
 * Reject non-finite quaternion components.
 */
fn validate_finite(components: &[Scalar; 4]) -> Result<(), MathError> {
    if components.iter().any(|component| !component.is_finite()) {
        return Err(MathError::NonFiniteInput);
    }
    Ok(())
}

/**
 * Return the greatest magnitude among four components.
 */
fn maximum_magnitude(components: &[Scalar; 4]) -> Scalar {
    components
        .iter()
        .map(|component| component.abs())
        .fold(0.0, Scalar::max)
}

/**
 * Compute the norm after dividing by the positive maximum magnitude.
 */
fn scaled_norm(components: &[Scalar; 4], maximum: Scalar) -> Scalar {
    components
        .iter()
        .fold(0.0, |sum, component| {
            let scaled = component / maximum;
            scaled.mul_add(scaled, sum)
        })
        .sqrt()
}
