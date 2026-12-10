use crate::{MathError, Scalar, Tolerance, Vector3};

/// A finite 3x3 matrix stored in row-major order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix3([[Scalar; 3]; 3]);

impl Matrix3 {
    /**
     * Create a matrix from finite row-major values.
     */
    pub fn new(rows: [[Scalar; 3]; 3]) -> Result<Self, MathError> {
        if rows
            .iter()
            .flat_map(|row| row.iter())
            .any(|value| !value.is_finite())
        {
            return Err(MathError::NonFiniteInput);
        }
        Ok(Self(rows))
    }

    /**
     * Create a matrix from rows without validating finiteness.
     */
    pub(crate) const fn from_finite_rows(rows: [[Scalar; 3]; 3]) -> Self {
        Self(rows)
    }

    /**
     * Return the identity matrix.
     */
    pub const fn identity() -> Self {
        Self([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    /**
     * Borrow the row-major values.
     */
    pub const fn as_array(&self) -> &[[Scalar; 3]; 3] {
        &self.0
    }

    /**
     * Read one entry by zero-based row and column, if present.
     */
    pub fn component(&self, row: usize, column: usize) -> Option<Scalar> {
        self.0
            .get(row)
            .and_then(|values| values.get(column))
            .copied()
    }

    /**
     * Multiply by a three-dimensional column vector.
     */
    pub fn multiply_vector(&self, vector: &Vector3) -> Result<Vector3, MathError> {
        Vector3::new(
            row_dot(&self.0[0], vector.as_array())?,
            row_dot(&self.0[1], vector.as_array())?,
            row_dot(&self.0[2], vector.as_array())?,
        )
    }

    /**
     * Multiply two matrices, rejecting an unrepresentable result.
     */
    pub fn multiply(&self, other: &Self) -> Result<Self, MathError> {
        let mut rows = [[0.0; 3]; 3];
        for (row_index, row) in rows.iter_mut().enumerate() {
            for (column_index, value) in row.iter_mut().enumerate() {
                *value = self.0[row_index][0].mul_add(
                    other.0[0][column_index],
                    self.0[row_index][1].mul_add(
                        other.0[1][column_index],
                        self.0[row_index][2] * other.0[2][column_index],
                    ),
                );
                if !value.is_finite() {
                    return Err(MathError::NonFiniteResult);
                }
            }
        }
        Ok(Self(rows))
    }

    /**
     * Return the transpose.
     */
    pub const fn transpose(&self) -> Self {
        Self([
            [self.0[0][0], self.0[1][0], self.0[2][0]],
            [self.0[0][1], self.0[1][1], self.0[2][1]],
            [self.0[0][2], self.0[1][2], self.0[2][2]],
        ])
    }

    /**
     * Compute the determinant.
     */
    pub fn determinant(&self) -> Result<Scalar, MathError> {
        let value = self.0[0][0] * (self.0[1][1] * self.0[2][2] - self.0[1][2] * self.0[2][1])
            - self.0[0][1] * (self.0[1][0] * self.0[2][2] - self.0[1][2] * self.0[2][0])
            + self.0[0][2] * (self.0[1][0] * self.0[2][1] - self.0[1][1] * self.0[2][0]);
        if value.is_finite() {
            Ok(value)
        } else {
            Err(MathError::NonFiniteResult)
        }
    }

    /**
     * Compare entries with explicit absolute and relative bounds.
     */
    pub fn approximately_equals(&self, other: &Self, tolerance: Tolerance) -> bool {
        self.0.iter().zip(&other.0).all(|(left, right)| {
            left.iter()
                .zip(right.iter())
                .all(|(&left, &right)| tolerance.matches(left, right))
        })
    }
}

/**
 * Compute one row-vector dot product with finite accumulation.
 */
fn row_dot(row: &[Scalar; 3], vector: &[Scalar; 3]) -> Result<Scalar, MathError> {
    let value = row[0].mul_add(vector[0], row[1].mul_add(vector[1], row[2] * vector[2]));
    if value.is_finite() {
        Ok(value)
    } else {
        Err(MathError::NonFiniteResult)
    }
}
