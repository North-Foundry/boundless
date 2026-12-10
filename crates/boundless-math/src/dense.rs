use crate::{MathError, Scalar, Tolerance};

/// A finite runtime-dimensional matrix stored contiguously in row-major order.
#[derive(Clone, Debug, PartialEq)]
pub struct DenseMatrix {
    rows: usize,
    columns: usize,
    values: Vec<Scalar>,
}

impl DenseMatrix {
    /**
     * Create a positive-dimensional matrix from finite row-major values.
     */
    pub fn new(
        rows: usize,
        columns: usize,
        values: impl Into<Vec<Scalar>>,
    ) -> Result<Self, MathError> {
        if rows == 0 || columns == 0 {
            return Err(MathError::InvalidMatrixShape);
        }
        let values = values.into();
        let expected = rows
            .checked_mul(columns)
            .ok_or(MathError::InvalidMatrixShape)?;
        if values.len() != expected {
            return Err(MathError::InvalidMatrixShape);
        }
        if values.iter().any(|value| !value.is_finite()) {
            return Err(MathError::NonFiniteInput);
        }
        Ok(Self {
            rows,
            columns,
            values,
        })
    }

    /**
     * Create a zero-filled matrix.
     */
    pub fn zeros(rows: usize, columns: usize) -> Result<Self, MathError> {
        if rows == 0 || columns == 0 {
            return Err(MathError::InvalidMatrixShape);
        }
        let length = rows
            .checked_mul(columns)
            .ok_or(MathError::InvalidMatrixShape)?;
        Ok(Self {
            rows,
            columns,
            values: vec![0.0; length],
        })
    }

    /**
     * Create a square identity matrix.
     */
    pub fn identity(dimension: usize) -> Result<Self, MathError> {
        if dimension == 0 {
            return Err(MathError::InvalidMatrixShape);
        }
        let mut matrix = Self::zeros(dimension, dimension)?;
        for index in 0..dimension {
            matrix.set(index, index, 1.0)?;
        }
        Ok(matrix)
    }

    /**
     * Return the row count.
     */
    pub const fn rows(&self) -> usize {
        self.rows
    }

    /**
     * Return the column count.
     */
    pub const fn columns(&self) -> usize {
        self.columns
    }

    /**
     * Borrow the row-major values.
     */
    pub fn values(&self) -> &[Scalar] {
        &self.values
    }

    /**
     * Mutably borrow the row-major values for workspace construction.
     */
    pub fn values_mut(&mut self) -> &mut [Scalar] {
        &mut self.values
    }

    /**
     * Read one entry by zero-based row and column, if present.
     */
    pub fn value(&self, row: usize, column: usize) -> Option<Scalar> {
        if row >= self.rows || column >= self.columns {
            return None;
        }
        self.values.get(row * self.columns + column).copied()
    }

    /**
     * Write one finite entry by zero-based row and column.
     */
    pub fn set(&mut self, row: usize, column: usize, value: Scalar) -> Result<(), MathError> {
        if row >= self.rows || column >= self.columns {
            return Err(MathError::InvalidMatrixShape);
        }
        if !value.is_finite() {
            return Err(MathError::NonFiniteInput);
        }
        self.values[row * self.columns + column] = value;
        Ok(())
    }

    /**
     * Return the matrix transpose.
     */
    pub fn transpose(&self) -> Result<Self, MathError> {
        let mut result = Self::zeros(self.columns, self.rows)?;
        for row in 0..self.rows {
            for column in 0..self.columns {
                result.set(column, row, self.values[row * self.columns + column])?;
            }
        }
        Ok(result)
    }

    /**
     * Multiply two matrices, rejecting dimension or arithmetic failures.
     */
    pub fn multiply(&self, other: &Self) -> Result<Self, MathError> {
        if self.columns != other.rows {
            return Err(MathError::DimensionMismatch {
                expected: self.columns,
                actual: other.rows,
            });
        }
        let mut result = Self::zeros(self.rows, other.columns)?;
        for row in 0..self.rows {
            for column in 0..other.columns {
                let mut sum = 0.0;
                for inner in 0..self.columns {
                    sum = self.values[row * self.columns + inner]
                        .mul_add(other.values[inner * other.columns + column], sum);
                }
                result.set(row, column, sum)?;
            }
        }
        Ok(result)
    }

    /**
     * Multiply this matrix by a vector into preallocated output storage.
     */
    pub fn multiply_vector_into(
        &self,
        vector: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), MathError> {
        if vector.len() != self.columns {
            return Err(MathError::DimensionMismatch {
                expected: self.columns,
                actual: vector.len(),
            });
        }
        if output.len() != self.rows {
            return Err(MathError::DimensionMismatch {
                expected: self.rows,
                actual: output.len(),
            });
        }
        for (row, value) in output.iter_mut().enumerate() {
            let mut sum = 0.0;
            for (&matrix_value, &vector_value) in self.values
                [row * self.columns..(row + 1) * self.columns]
                .iter()
                .zip(vector)
            {
                sum = matrix_value.mul_add(vector_value, sum);
            }
            if !sum.is_finite() {
                return Err(MathError::NonFiniteResult);
            }
            *value = sum;
        }
        Ok(())
    }

    /**
     * Compare entries with explicit absolute and relative bounds.
     */
    pub fn approximately_equals(&self, other: &Self, tolerance: Tolerance) -> bool {
        self.rows == other.rows
            && self.columns == other.columns
            && self
                .values
                .iter()
                .zip(&other.values)
                .all(|(&left, &right)| tolerance.matches(left, right))
    }

    /**
     * Solve a symmetric positive-definite system with Cholesky factorization.
     * This allocates temporary storage and is intended for setup code.
     */
    pub fn cholesky_solve(&self, right_hand_side: &[Scalar]) -> Result<Vec<Scalar>, MathError> {
        let mut factor = vec![0.0; self.rows * self.columns];
        let mut solution = vec![0.0; self.rows];
        self.cholesky_solve_into(right_hand_side, &mut factor, &mut solution)?;
        Ok(solution)
    }

    /**
     * Solve a symmetric positive-definite system into preallocated factor and
     * solution storage. The factor workspace must hold `n * n` scalars.
     */
    pub fn cholesky_solve_into(
        &self,
        right_hand_side: &[Scalar],
        factor: &mut [Scalar],
        solution: &mut [Scalar],
    ) -> Result<(), MathError> {
        if self.columns != self.rows {
            return Err(MathError::InvalidMatrixShape);
        }
        cholesky_solve_slices(self.rows, &self.values, right_hand_side, factor, solution)
    }

    /**
     * Solve a square dense system with LU factorization and partial pivoting.
     * This allocates and is intended for non-symmetric setup-time systems.
     */
    pub fn lu_solve(&self, right_hand_side: &[Scalar]) -> Result<Vec<Scalar>, MathError> {
        let dimension = self.rows;
        if self.columns != dimension {
            return Err(MathError::InvalidMatrixShape);
        }
        if right_hand_side.len() != dimension {
            return Err(MathError::DimensionMismatch {
                expected: dimension,
                actual: right_hand_side.len(),
            });
        }
        let mut matrix = self.values.clone();
        let mut solution = right_hand_side.to_vec();
        for pivot in 0..dimension {
            let mut best = pivot;
            let mut best_magnitude = matrix[pivot * dimension + pivot].abs();
            for row in (pivot + 1)..dimension {
                let magnitude = matrix[row * dimension + pivot].abs();
                if magnitude > best_magnitude {
                    best = row;
                    best_magnitude = magnitude;
                }
            }
            if best_magnitude == 0.0 {
                return Err(MathError::SingularMatrix);
            }
            if best != pivot {
                for column in 0..dimension {
                    matrix.swap(pivot * dimension + column, best * dimension + column);
                }
                solution.swap(pivot, best);
            }
            let diagonal = matrix[pivot * dimension + pivot];
            for row in (pivot + 1)..dimension {
                let factor = matrix[row * dimension + pivot] / diagonal;
                matrix[row * dimension + pivot] = factor;
                for column in (pivot + 1)..dimension {
                    matrix[row * dimension + column] -= factor * matrix[pivot * dimension + column];
                }
            }
        }
        for row in 0..dimension {
            let mut sum = solution[row];
            for column in 0..row {
                sum -= matrix[row * dimension + column] * solution[column];
            }
            solution[row] = sum;
        }
        for row in (0..dimension).rev() {
            let mut sum = solution[row];
            for column in (row + 1)..dimension {
                sum -= matrix[row * dimension + column] * solution[column];
            }
            let diagonal = matrix[row * dimension + row];
            if diagonal == 0.0 {
                return Err(MathError::SingularMatrix);
            }
            solution[row] = sum / diagonal;
        }
        if solution.iter().any(|value| !value.is_finite()) {
            return Err(MathError::NonFiniteResult);
        }
        Ok(solution)
    }
}

/**
 * Solve one symmetric positive-definite system from row-major factor storage.
 *
 * The factor and solution buffers are caller-provided and are fully
 * overwritten. A non-positive or non-finite pivot reports
 * [`MathError::NotPositiveDefinite`]; an unrepresentable triangular solve
 * reports [`MathError::NumericalFailure`].
 */
pub(crate) fn cholesky_solve_slices(
    dimension: usize,
    normal: &[Scalar],
    right_hand_side: &[Scalar],
    factor: &mut [Scalar],
    solution: &mut [Scalar],
) -> Result<(), MathError> {
    if dimension == 0 {
        return Err(MathError::InvalidMatrixShape);
    }
    let square = dimension
        .checked_mul(dimension)
        .ok_or(MathError::DimensionOverflow)?;
    if normal.len() != square {
        return Err(MathError::InvalidMatrixShape);
    }
    if right_hand_side.len() != dimension || solution.len() != dimension {
        return Err(MathError::DimensionMismatch {
            expected: dimension,
            actual: right_hand_side.len(),
        });
    }
    if factor.len() != square {
        return Err(MathError::DimensionMismatch {
            expected: square,
            actual: factor.len(),
        });
    }
    factor.fill(0.0);
    for row in 0..dimension {
        for column in 0..=row {
            let mut sum = normal[row * dimension + column];
            for inner in 0..column {
                sum -= factor[row * dimension + inner] * factor[column * dimension + inner];
            }
            if row == column {
                if sum <= 0.0 || !sum.is_finite() {
                    return Err(MathError::NotPositiveDefinite);
                }
                factor[row * dimension + column] = sum.sqrt();
            } else {
                let diagonal = factor[column * dimension + column];
                if diagonal == 0.0 {
                    return Err(MathError::NotPositiveDefinite);
                }
                factor[row * dimension + column] = sum / diagonal;
                if !factor[row * dimension + column].is_finite() {
                    return Err(MathError::NumericalFailure);
                }
            }
        }
    }
    for row in 0..dimension {
        let mut sum = right_hand_side[row];
        for column in 0..row {
            sum -= factor[row * dimension + column] * solution[column];
        }
        let diagonal = factor[row * dimension + row];
        if diagonal == 0.0 {
            return Err(MathError::NotPositiveDefinite);
        }
        solution[row] = sum / diagonal;
        if !solution[row].is_finite() {
            return Err(MathError::NumericalFailure);
        }
    }
    for row in (0..dimension).rev() {
        let mut sum = solution[row];
        for column in (row + 1)..dimension {
            sum -= factor[column * dimension + row] * solution[column];
        }
        let diagonal = factor[row * dimension + row];
        solution[row] = sum / diagonal;
        if !solution[row].is_finite() {
            return Err(MathError::NumericalFailure);
        }
    }
    Ok(())
}
