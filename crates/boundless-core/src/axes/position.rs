use super::{AxisError, AxisSpace};
use boundless_math::{Point, Scalar};

/// Absolute finite coordinates bound to a specific ordered axis space.
#[derive(Clone, Debug, PartialEq)]
pub struct Position {
    axis_space: AxisSpace,
    point: Point,
}

impl Position {
    /**
     * Bind coordinates to an axis space after validating count and finiteness.
     */
    pub(super) fn new(axis_space: AxisSpace, coordinates: Vec<Scalar>) -> Result<Self, AxisError> {
        if coordinates.len() != axis_space.dimension() {
            return Err(AxisError::DimensionMismatch {
                expected: axis_space.dimension(),
                actual: coordinates.len(),
            });
        }
        let point = Point::new(coordinates).map_err(|error| match error {
            boundless_math::MathError::NonFiniteInput => AxisError::NonFiniteCoordinate,
            error => AxisError::Math(error),
        })?;
        Ok(Self { axis_space, point })
    }

    /**
     * Borrow the axis space that gives these coordinates their identity.
     */
    pub fn axis_space(&self) -> &AxisSpace {
        &self.axis_space
    }

    /**
     * Borrow the affine point used by coordinate-space mathematics.
     */
    pub(crate) fn point(&self) -> &Point {
        &self.point
    }

    /**
     * Borrow coordinates in configured axis order.
     */
    pub fn as_slice(&self) -> &[Scalar] {
        self.point.as_slice()
    }

    /**
     * Copy coordinates from a compatible position while retaining this storage.
     * The caller must establish axis-space compatibility first.
     */
    pub(crate) fn copy_coordinates_from(&mut self, other: &Position) {
        debug_assert!(self.axis_space.is_compatible(&other.axis_space));
        self.point
            .copy_from_slice(other.as_slice())
            .expect("compatible finite coordinates");
    }

    /**
     * Validate and copy sampled coordinates into existing position storage.
     */
    pub(crate) fn copy_coordinates_from_slice(
        &mut self,
        coordinates: &[Scalar],
    ) -> Result<(), AxisError> {
        self.point
            .copy_from_slice(coordinates)
            .map_err(|error| match error {
                boundless_math::MathError::NonFiniteInput => AxisError::NonFiniteCoordinate,
                boundless_math::MathError::DimensionMismatch { expected, actual } => {
                    AxisError::DimensionMismatch { expected, actual }
                }
                error => AxisError::Math(error),
            })
    }

    /**
     * Resolve and return a coordinate by exact axis name.
     */
    pub fn coordinate(&self, name: &str) -> Result<Scalar, AxisError> {
        let id = self.axis_space.axis_id(name)?;
        self.coordinate_at(id.index())
    }

    /**
     * Return a coordinate by zero-based index, reporting an invalid index.
     */
    pub fn coordinate_at(&self, index: usize) -> Result<Scalar, AxisError> {
        self.point
            .coordinate(index)
            .ok_or(AxisError::InvalidAxisId(index))
    }
}
