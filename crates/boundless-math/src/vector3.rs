use crate::{MathError, Scalar, Tolerance};

/// A finite three-dimensional displacement with private fixed-size storage.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vector3([Scalar; 3]);

impl Vector3 {
    /**
     * Create a vector from finite components.
     */
    pub fn new(x: Scalar, y: Scalar, z: Scalar) -> Result<Self, MathError> {
        Self::from_array([x, y, z])
    }

    /**
     * Create a vector from a finite three-component array.
     */
    pub fn from_array(components: [Scalar; 3]) -> Result<Self, MathError> {
        if components.iter().any(|component| !component.is_finite()) {
            return Err(MathError::NonFiniteInput);
        }
        Ok(Self(components))
    }

    /**
     * Return the zero vector.
     */
    pub const fn zero() -> Self {
        Self([0.0; 3])
    }

    /**
     * Return the positive X unit vector.
     */
    pub const fn unit_x() -> Self {
        Self([1.0, 0.0, 0.0])
    }

    /**
     * Return the positive Y unit vector.
     */
    pub const fn unit_y() -> Self {
        Self([0.0, 1.0, 0.0])
    }

    /**
     * Return the positive Z unit vector.
     */
    pub const fn unit_z() -> Self {
        Self([0.0, 0.0, 1.0])
    }

    /**
     * Return the negative Z unit vector.
     */
    pub const fn negative_unit_z() -> Self {
        Self([0.0, 0.0, -1.0])
    }

    /**
     * Return the X component.
     */
    pub const fn x(&self) -> Scalar {
        self.0[0]
    }

    /**
     * Return the Y component.
     */
    pub const fn y(&self) -> Scalar {
        self.0[1]
    }

    /**
     * Return the Z component.
     */
    pub const fn z(&self) -> Scalar {
        self.0[2]
    }

    /**
     * Read a component by zero-based index, if present.
     */
    pub fn component(&self, index: usize) -> Option<Scalar> {
        self.0.get(index).copied()
    }

    /**
     * Borrow all three components in X, Y, Z order.
     */
    pub const fn as_array(&self) -> &[Scalar; 3] {
        &self.0
    }

    /**
     * Report whether every component is finite. Construction already
     * guarantees this invariant; the query supports defensive callers.
     */
    pub fn is_finite(&self) -> bool {
        self.0.iter().all(|component| component.is_finite())
    }

    /**
     * Add two finite vectors, rejecting an unrepresentable result.
     */
    pub fn add(&self, other: &Self) -> Result<Self, MathError> {
        self.zip_map(other, |left, right| left + right)
    }

    /**
     * Subtract two finite vectors, rejecting an unrepresentable result.
     */
    pub fn subtract(&self, other: &Self) -> Result<Self, MathError> {
        self.zip_map(other, |left, right| left - right)
    }

    /**
     * Multiply every component by a finite scalar.
     */
    pub fn scale(&self, factor: Scalar) -> Result<Self, MathError> {
        if !factor.is_finite() {
            return Err(MathError::NonFiniteInput);
        }
        self.map(|component| component * factor)
    }

    /**
     * Negate every component.
     */
    pub fn negate(&self) -> Self {
        Self(self.0.map(|component| -component))
    }

    /**
     * Compute the dot product of two vectors.
     */
    pub fn dot(&self, other: &Self) -> Result<Scalar, MathError> {
        let sum = self.0[0].mul_add(
            other.0[0],
            self.0[1].mul_add(other.0[1], self.0[2] * other.0[2]),
        );
        require_finite(sum)
    }

    /**
     * Compute the right-handed cross product.
     */
    pub fn cross(&self, other: &Self) -> Result<Self, MathError> {
        Self::from_array([
            self.0[1].mul_add(other.0[2], -self.0[2] * other.0[1]),
            self.0[2].mul_add(other.0[0], -self.0[0] * other.0[2]),
            self.0[0].mul_add(other.0[1], -self.0[1] * other.0[0]),
        ])
    }

    /**
     * Compute the Euclidean norm with a scaled sum of squares.
     */
    pub fn norm(&self) -> Result<Scalar, MathError> {
        let maximum = self.maximum_magnitude();
        if maximum == 0.0 {
            return Ok(0.0);
        }
        require_finite(maximum * self.scaled_norm(maximum))
    }

    /**
     * Compute the squared Euclidean norm, rejecting an unrepresentable result.
     */
    pub fn squared_norm(&self) -> Result<Scalar, MathError> {
        let maximum = self.maximum_magnitude();
        if maximum == 0.0 {
            return Ok(0.0);
        }
        require_finite(maximum * (maximum * self.scaled_squared_norm(maximum)))
    }

    /**
     * Return a unit vector, rejecting the zero vector and overflow.
     */
    pub fn normalized(&self) -> Result<Self, MathError> {
        let maximum = self.maximum_magnitude();
        if maximum == 0.0 {
            return Err(MathError::ZeroNorm);
        }
        let scaled_norm = self.scaled_norm(maximum);
        self.map(|component| (component / maximum) / scaled_norm)
    }

    /**
     * Compare components with explicit absolute and relative bounds.
     */
    pub fn approximately_equals(&self, other: &Self, tolerance: Tolerance) -> bool {
        self.0
            .iter()
            .zip(&other.0)
            .all(|(&left, &right)| tolerance.matches(left, right))
    }

    /**
     * Apply an operation to matching components and validate the result.
     */
    fn zip_map(
        &self,
        other: &Self,
        operation: impl Fn(Scalar, Scalar) -> Scalar,
    ) -> Result<Self, MathError> {
        Self::from_array([
            operation(self.0[0], other.0[0]),
            operation(self.0[1], other.0[1]),
            operation(self.0[2], other.0[2]),
        ])
    }

    /**
     * Apply an operation to every component and validate the result.
     */
    fn map(&self, operation: impl Fn(Scalar) -> Scalar) -> Result<Self, MathError> {
        Self::from_array(self.0.map(operation))
    }

    /**
     * Return the greatest component magnitude.
     */
    fn maximum_magnitude(&self) -> Scalar {
        self.0
            .iter()
            .map(|component| component.abs())
            .fold(0.0, Scalar::max)
    }

    /**
     * Sum scaled squares without intermediate overflow.
     */
    fn scaled_squared_norm(&self, maximum: Scalar) -> Scalar {
        self.0.iter().fold(0.0, |sum, component| {
            let scaled = component / maximum;
            scaled.mul_add(scaled, sum)
        })
    }

    /**
     * Compute the scaled norm from the greatest component magnitude.
     */
    fn scaled_norm(&self, maximum: Scalar) -> Scalar {
        self.scaled_squared_norm(maximum).sqrt()
    }
}

/**
 * Reject a non-finite arithmetic result.
 */
fn require_finite(value: Scalar) -> Result<Scalar, MathError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(MathError::NonFiniteResult)
    }
}
