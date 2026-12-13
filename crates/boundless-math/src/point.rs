use crate::scalar::{finite_result, require_dimension, validate_components, zero_components};
use crate::{MathError, Scalar, Tolerance, Vector, interpolate_component};

/// A finite position in a positive-dimensional affine space.
#[derive(Clone, Debug, PartialEq)]
pub struct Point(Vec<Scalar>);

impl Point {
    /**
     * Store finite coordinates, rejecting an empty point.
     */
    pub fn new(coordinates: impl Into<Vec<Scalar>>) -> Result<Self, MathError> {
        let coordinates = coordinates.into();
        validate_components(&coordinates)?;
        Ok(Self(coordinates))
    }

    /**
     * Construct the origin in the specified positive dimension.
     */
    pub fn origin(dimension: usize) -> Result<Self, MathError> {
        zero_components(dimension).map(Self)
    }

    /**
     * Return the number of coordinates.
     */
    pub fn dimension(&self) -> usize {
        self.0.len()
    }

    /**
     * Read a coordinate by zero-based index, if present.
     */
    pub fn coordinate(&self, index: usize) -> Option<Scalar> {
        self.0.get(index).copied()
    }

    /**
     * Borrow the ordered coordinates without allowing mutation.
     */
    pub fn as_slice(&self) -> &[Scalar] {
        &self.0
    }

    /**
     * Validate and copy coordinates into existing point storage.
     */
    pub fn copy_from_slice(&mut self, values: &[Scalar]) -> Result<(), MathError> {
        require_dimension(self.dimension(), values.len())?;
        validate_components(values)?;
        self.0.copy_from_slice(values);
        Ok(())
    }

    /**
     * Return the vector from this point to the target, rejecting a dimension
     * mismatch or unrepresentable displacement.
     */
    pub fn displacement_to(&self, target: &Self) -> Result<Vector, MathError> {
        require_dimension(self.dimension(), target.dimension())?;
        let components = self
            .0
            .iter()
            .zip(&target.0)
            .map(|(&start, &end)| finite_result(end - start))
            .collect::<Result<Vec<_>, _>>()?;
        Vector::new(components)
    }

    /**
     * Translate the point by adding an equal-dimensional displacement.
     */
    pub fn translated(&self, displacement: &Vector) -> Result<Self, MathError> {
        self.translate(displacement, |coordinate, component| coordinate + component)
    }

    /**
     * Translate the point by subtracting an equal-dimensional displacement.
     */
    pub fn translated_back(&self, displacement: &Vector) -> Result<Self, MathError> {
        self.translate(displacement, |coordinate, component| coordinate - component)
    }

    /**
     * Compute Euclidean distance using a norm that avoids raw squaring.
     */
    pub fn distance_to(&self, target: &Self) -> Result<Scalar, MathError> {
        self.displacement_to(target)?.norm()
    }

    /**
     * Interpolate to an equal-dimensional target at progress within [0, 1].
     */
    pub fn interpolate(&self, target: &Self, progress: Scalar) -> Result<Self, MathError> {
        require_dimension(self.dimension(), target.dimension())?;
        self.0
            .iter()
            .zip(&target.0)
            .map(|(&start, &end)| interpolate_component(start, end, progress))
            .collect::<Result<_, _>>()
            .map(Self)
    }

    /**
     * Compare coordinates using explicit bounds. Dimensions must match.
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
     * Combine each coordinate with its matching displacement component,
     * rejecting dimension mismatches and overflow.
     */
    fn translate(
        &self,
        displacement: &Vector,
        operation: impl Fn(Scalar, Scalar) -> Scalar,
    ) -> Result<Self, MathError> {
        require_dimension(self.dimension(), displacement.dimension())?;
        self.0
            .iter()
            .zip(displacement.as_slice())
            .map(|(&coordinate, &component)| finite_result(operation(coordinate, component)))
            .collect::<Result<_, _>>()
            .map(Self)
    }
}
