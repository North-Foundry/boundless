//! Actuator-to-joint coordinate transmission contracts.

use boundless_math::{DenseMatrix, MathError, Scalar};

use crate::KinematicsError;

/// A mapping from actuator coordinates into selected joint coordinates.
pub trait Transmission: Send + Sync {
    /**
     * Return the actuator input dimension.
     */
    fn input_dimension(&self) -> usize;

    /**
     * Return the selected joint output dimension.
     */
    fn output_dimension(&self) -> usize;

    /**
     * Map finite actuator coordinates into preallocated joint output storage.
     */
    fn apply(&self, actuator: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError>;

    /**
     * Map joint coordinates back into actuator coordinates when the mapping
     * supports a reliable inverse. The default rejects the operation explicitly.
     */
    fn apply_inverse(
        &self,
        _joint: &[Scalar],
        _output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        Err(KinematicsError::UnsupportedTransmissionInverse {
            reason: "transmission does not implement an inverse mapping".to_owned(),
        })
    }
}

/// An identity mapping between equal-dimensional actuator and joint vectors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DirectTransmission {
    dimension: usize,
}

impl DirectTransmission {
    /**
     * Create a direct transmission with a positive dimension.
     */
    pub fn new(dimension: usize) -> Result<Self, KinematicsError> {
        if dimension == 0 {
            return Err(KinematicsError::InvalidTransmission {
                reason: "transmission dimension must be positive".to_owned(),
            });
        }
        Ok(Self { dimension })
    }
}

impl Transmission for DirectTransmission {
    /**
     * Return the shared input and output dimension.
     */
    fn input_dimension(&self) -> usize {
        self.dimension
    }

    /**
     * Return the shared input and output dimension.
     */
    fn output_dimension(&self) -> usize {
        self.dimension
    }

    /**
     * Copy validated actuator coordinates into the joint output.
     */
    fn apply(&self, actuator: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        validate_vector("actuator", actuator, self.dimension)?;
        validate_output(output, self.dimension)?;
        output.copy_from_slice(actuator);
        Ok(())
    }

    /**
     * Copy joint coordinates back into the actuator vector.
     */
    fn apply_inverse(
        &self,
        joint: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.apply(joint, output)
    }
}

/// An affine mapping `q = A * a + b` with rectangular matrix dimensions.
#[derive(Clone, Debug, PartialEq)]
pub struct AffineTransmission {
    matrix: DenseMatrix,
    offset: Vec<Scalar>,
}

impl AffineTransmission {
    /**
     * Store a finite rectangular matrix and an offset matching its row count.
     */
    pub fn new(matrix: DenseMatrix, offset: Vec<Scalar>) -> Result<Self, KinematicsError> {
        if offset.len() != matrix.rows() {
            return Err(KinematicsError::DimensionMismatch {
                expected: matrix.rows(),
                actual: offset.len(),
            });
        }
        if offset.iter().any(|value| !value.is_finite()) {
            return Err(KinematicsError::InvalidTransmission {
                reason: "affine offset must be finite".to_owned(),
            });
        }
        Ok(Self { matrix, offset })
    }

    /**
     * Return the coefficient matrix.
     */
    pub const fn matrix(&self) -> &DenseMatrix {
        &self.matrix
    }

    /**
     * Borrow the additive offset.
     */
    pub fn offset(&self) -> &[Scalar] {
        &self.offset
    }
}

impl Transmission for AffineTransmission {
    /**
     * Return the matrix column count.
     */
    fn input_dimension(&self) -> usize {
        self.matrix.columns()
    }

    /**
     * Return the matrix row count.
     */
    fn output_dimension(&self) -> usize {
        self.matrix.rows()
    }

    /**
     * Evaluate `A * a + b` into preallocated output storage.
     */
    fn apply(&self, actuator: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        validate_vector("actuator", actuator, self.input_dimension())?;
        validate_output(output, self.output_dimension())?;
        self.matrix.multiply_vector_into(actuator, output)?;
        for (value, offset) in output.iter_mut().zip(&self.offset) {
            *value += offset;
            if !value.is_finite() {
                return Err(KinematicsError::NumericalFailure {
                    reason: "affine transmission overflowed".to_owned(),
                });
            }
        }
        Ok(())
    }

    /**
     * Invert a square nonsingular affine mapping with LU factorization.
     * Rectangular mappings and singular coefficient matrices are rejected.
     */
    fn apply_inverse(
        &self,
        joint: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        if self.matrix.rows() != self.matrix.columns() {
            return Err(KinematicsError::UnsupportedTransmissionInverse {
                reason: "affine inverse requires a square coefficient matrix".to_owned(),
            });
        }
        validate_vector("joint", joint, self.output_dimension())?;
        validate_output(output, self.input_dimension())?;
        let shifted = joint
            .iter()
            .zip(&self.offset)
            .map(|(coordinate, offset)| coordinate - offset)
            .collect::<Vec<_>>();
        match self.matrix.lu_solve(&shifted) {
            Ok(solution) => {
                output.copy_from_slice(&solution);
                Ok(())
            }
            Err(MathError::SingularMatrix) => {
                Err(KinematicsError::UnsupportedTransmissionInverse {
                    reason: "affine coefficient matrix is singular".to_owned(),
                })
            }
            Err(error) => Err(error.into()),
        }
    }
}

/**
 * Validate finite input storage of an expected length.
 */
fn validate_vector(
    label: &'static str,
    values: &[Scalar],
    expected: usize,
) -> Result<(), KinematicsError> {
    if values.len() != expected {
        return Err(KinematicsError::DimensionMismatch {
            expected,
            actual: values.len(),
        });
    }
    if values.iter().any(|value| !value.is_finite()) {
        return Err(KinematicsError::InvalidTransmission {
            reason: format!("{label} coordinates must be finite"),
        });
    }
    Ok(())
}

/**
 * Validate preallocated output storage of an expected length.
 */
fn validate_output(output: &[Scalar], expected: usize) -> Result<(), KinematicsError> {
    if output.len() != expected {
        return Err(KinematicsError::DimensionMismatch {
            expected,
            actual: output.len(),
        });
    }
    Ok(())
}
