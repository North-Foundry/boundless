use crate::scalar::{finite_result, require_dimension, validate_components, zero_components};
use crate::{MathError, Scalar, Tolerance};

/**
 * Compute a stable Euclidean norm for a finite component slice without
 * allocating a temporary vector.
 */
pub fn stable_norm(components: &[Scalar]) -> Scalar {
    components
        .iter()
        .fold(0.0, |norm, component| norm.hypot(*component))
}

/// A finite displacement or direction with a positive runtime dimension.
#[derive(Clone, Debug, PartialEq)]
pub struct Vector(Vec<Scalar>);

impl Vector {
    /**
     * Store finite components, rejecting an empty vector.
     */
    pub fn new(components: impl Into<Vec<Scalar>>) -> Result<Self, MathError> {
        let components = components.into();
        validate_components(&components)?;
        Ok(Self(components))
    }

    /**
     * Return a zero displacement of the given positive dimension.
     */
    pub fn zero(dimension: usize) -> Result<Self, MathError> {
        zero_components(dimension).map(Self)
    }

    /**
     * Return the number of components.
     */
    pub fn dimension(&self) -> usize {
        self.0.len()
    }

    /**
     * Read a component by zero-based index, if present.
     */
    pub fn component(&self, index: usize) -> Option<Scalar> {
        self.0.get(index).copied()
    }

    /**
     * Borrow the ordered components without allowing mutation.
     */
    pub fn as_slice(&self) -> &[Scalar] {
        &self.0
    }

    /**
     * Add equal-dimensional displacements, rejecting overflow.
     */
    pub fn add(&self, other: &Self) -> Result<Self, MathError> {
        self.combine(other, |left, right| left + right)
    }

    /**
     * Subtract equal-dimensional displacements, rejecting overflow.
     */
    pub fn subtract(&self, other: &Self) -> Result<Self, MathError> {
        self.combine(other, |left, right| left - right)
    }

    /**
     * Multiply every component by a finite factor, rejecting overflow.
     */
    pub fn scale(&self, factor: Scalar) -> Result<Self, MathError> {
        self.map_factor(factor, |component| component * factor)
    }

    /**
     * Divide every component by a finite, nonzero divisor, rejecting overflow.
     */
    pub fn divide(&self, divisor: Scalar) -> Result<Self, MathError> {
        if divisor == 0.0 {
            return Err(MathError::DivisionByZero);
        }
        self.map_factor(divisor, |component| component / divisor)
    }

    /**
     * Compute the dot product of equal-dimensional vectors in component order.
     * Reject any non-finite partial result.
     */
    pub fn dot(&self, other: &Self) -> Result<Scalar, MathError> {
        require_dimension(self.dimension(), other.dimension())?;
        self.0
            .iter()
            .zip(&other.0)
            .try_fold(0.0, |sum, (&left, &right)| {
                finite_result(left.mul_add(right, sum))
            })
    }

    /**
     * Compute the squared Euclidean norm, scaling before squaring to avoid
     * losing small terms individually. Reject overflow.
     */
    pub fn squared_norm(&self) -> Result<Scalar, MathError> {
        let maximum = self.maximum_magnitude();
        if maximum == 0.0 {
            return Ok(0.0);
        }
        let scaled_squared_norm = self.scaled_squared_norm(maximum);
        finite_result(maximum * (maximum * scaled_squared_norm))
    }

    /**
     * Compute the Euclidean norm with a scaled sum of squares.
     */
    pub fn norm(&self) -> Result<Scalar, MathError> {
        let maximum = self.maximum_magnitude();
        if maximum == 0.0 {
            return Ok(0.0);
        }
        finite_result(maximum * self.scaled_squared_norm(maximum).sqrt())
    }

    /**
     * Compute a unit vector using scaled coordinates, even when the norm
     * of the original vector is unrepresentable. Reject the zero vector.
     */
    pub fn normalized(&self) -> Result<Self, MathError> {
        let maximum = self.maximum_magnitude();
        if maximum == 0.0 {
            return Err(MathError::ZeroNorm);
        }
        let scaled_norm = self.scaled_squared_norm(maximum).sqrt();
        self.map_factor(maximum, |component| (component / maximum) / scaled_norm)
    }

    /**
     * Return the greatest magnitude among the finite components.
     */
    fn maximum_magnitude(&self) -> Scalar {
        self.0
            .iter()
            .map(|value| value.abs())
            .fold(0.0, Scalar::max)
    }

    /**
     * Sum squares after dividing by the positive maximum magnitude.
     */
    fn scaled_squared_norm(&self, maximum: Scalar) -> Scalar {
        self.0.iter().fold(0.0, |sum, component| {
            let scaled = component / maximum;
            scaled.mul_add(scaled, sum)
        })
    }

    /**
     * Compare components using explicit bounds. Dimensions must match.
     */
    pub fn approximately_equals(&self, other: &Self, tolerance: Tolerance) -> bool {
        self.dimension() == other.dimension()
            && self
                .0
                .iter()
                .zip(&other.0)
                .all(|(&left, &right)| tolerance.matches(left, right))
    }

    /**
     * Apply a binary operation to matching components and reject overflow.
     */
    fn combine(
        &self,
        other: &Self,
        operation: impl Fn(Scalar, Scalar) -> Scalar,
    ) -> Result<Self, MathError> {
        require_dimension(self.dimension(), other.dimension())?;
        self.0
            .iter()
            .zip(&other.0)
            .map(|(&left, &right)| finite_result(operation(left, right)))
            .collect::<Result<_, _>>()
            .map(Self)
    }

    /**
     * Map a scalar operation after validating its parameter and each result.
     */
    fn map_factor(
        &self,
        factor: Scalar,
        operation: impl Fn(Scalar) -> Scalar,
    ) -> Result<Self, MathError> {
        if !factor.is_finite() {
            return Err(MathError::NonFiniteInput);
        }
        self.0
            .iter()
            .copied()
            .map(|component| finite_result(operation(component)))
            .collect::<Result<_, _>>()
            .map(Self)
    }
}
