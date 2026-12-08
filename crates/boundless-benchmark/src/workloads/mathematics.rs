//! Mathematics workloads over the public math types.

use std::hint::black_box;
use std::sync::OnceLock;

use boundless_sdk::{MathError, Point, Scalar, Vector};

use super::common;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

/// Vector operations exposed by boundless-math.
#[derive(Clone, Copy)]
enum VectorOperation {
    Add,
    Subtract,
    Scale,
    Dot,
    Norm,
}

#[derive(Clone, Copy)]
enum PointOperation {
    Distance,
    Interpolate,
}

/// Registered vector workload.
pub struct VectorWorkload;

/// Registered point workload.
pub struct PointWorkload;

impl BenchmarkWorkload for VectorWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "mathematics.vector",
                1,
                "Vector operation",
                "Measures one dynamic-dimensional vector operation.",
                BenchmarkCategory::Mathematics,
                vec![
                    ParameterSpec::required("operation", ParameterKind::Text),
                    ParameterSpec::required("dimension", ParameterKind::Integer),
                ],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let dimension = usize::try_from(
            parameters
                .integer("dimension")
                .ok_or_else(|| BenchmarkError::new("missing dimension"))?,
        )
        .ok()
        .filter(|dimension| (1..=32).contains(dimension))
        .ok_or_else(|| BenchmarkError::new("dimension must be between 1 and 32"))?;
        let operation = match common::text(parameters, "operation", "") {
            "add" => VectorOperation::Add,
            "subtract" => VectorOperation::Subtract,
            "scale" => VectorOperation::Scale,
            "dot" => VectorOperation::Dot,
            "norm" => VectorOperation::Norm,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported vector operation {other:?}"
                )));
            }
        };
        let left = Vector::new(common::coordinates(dimension, 0.0)).map_err(math_error)?;
        let right = Vector::new(common::coordinates(dimension, 5.0)).map_err(math_error)?;
        let expected = expected_vector(&left, &right, operation)?;
        Ok(Box::new(PreparedVector {
            left,
            right,
            operation,
            expected,
        }))
    }
}

impl BenchmarkWorkload for PointWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "mathematics.point",
                1,
                "Point operation",
                "Measures distance or linear interpolation between points.",
                BenchmarkCategory::Mathematics,
                vec![
                    ParameterSpec::required("operation", ParameterKind::Text),
                    ParameterSpec::required("dimension", ParameterKind::Integer),
                ],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let dimension = usize::try_from(
            parameters
                .integer("dimension")
                .ok_or_else(|| BenchmarkError::new("missing dimension"))?,
        )
        .ok()
        .filter(|dimension| (1..=32).contains(dimension))
        .ok_or_else(|| BenchmarkError::new("dimension must be between 1 and 32"))?;
        let operation = match common::text(parameters, "operation", "") {
            "distance" => PointOperation::Distance,
            "interpolate" => PointOperation::Interpolate,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported point operation {other:?}"
                )));
            }
        };
        let start = Point::new(common::coordinates(dimension, 0.0)).map_err(math_error)?;
        let target = Point::new(common::coordinates(dimension, 40.0)).map_err(math_error)?;
        let expected = match operation {
            PointOperation::Distance => Some(start.distance_to(&target).map_err(math_error)?),
            PointOperation::Interpolate => None,
        };
        Ok(Box::new(PreparedPoint {
            start,
            target,
            operation,
            expected,
        }))
    }
}

struct PreparedVector {
    left: Vector,
    right: Vector,
    operation: VectorOperation,
    expected: Expected,
}

enum Expected {
    Vector(Vector),
    Scalar(Scalar),
}

struct PreparedPoint {
    start: Point,
    target: Point,
    operation: PointOperation,
    expected: Option<Scalar>,
}

impl PreparedWorkload for PreparedVector {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            VectorOperation::Add => {
                black_box(self.left.add(&self.right).map_err(math_error)?);
            }
            VectorOperation::Subtract => {
                black_box(self.left.subtract(&self.right).map_err(math_error)?);
            }
            VectorOperation::Scale => {
                black_box(self.left.scale(0.5).map_err(math_error)?);
            }
            VectorOperation::Dot => {
                black_box(self.left.dot(&self.right).map_err(math_error)?);
            }
            VectorOperation::Norm => {
                black_box(self.left.norm().map_err(math_error)?);
            }
        }
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let actual = expected_vector(&self.left, &self.right, self.operation)?;
        match (&self.expected, actual) {
            (Expected::Vector(expected), Expected::Vector(actual))
                if expected.as_slice() == actual.as_slice() =>
            {
                Ok(())
            }
            (Expected::Scalar(expected), Expected::Scalar(actual))
                if expected.to_bits() == actual.to_bits() =>
            {
                Ok(())
            }
            _ => Err(BenchmarkError::new(
                "vector result did not match the expected value",
            )),
        }
    }
}

impl PreparedWorkload for PreparedPoint {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            PointOperation::Distance => {
                black_box(self.start.distance_to(&self.target).map_err(math_error)?);
            }
            PointOperation::Interpolate => {
                black_box(
                    self.start
                        .interpolate(&self.target, 0.5)
                        .map_err(math_error)?,
                );
            }
        }
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        match self.operation {
            PointOperation::Distance => {
                let actual = self.start.distance_to(&self.target).map_err(math_error)?;
                if self
                    .expected
                    .is_some_and(|expected| expected.to_bits() == actual.to_bits())
                {
                    Ok(())
                } else {
                    Err(BenchmarkError::new(
                        "distance did not match the expected value",
                    ))
                }
            }
            PointOperation::Interpolate => {
                let midpoint = self
                    .start
                    .interpolate(&self.target, 0.5)
                    .map_err(math_error)?;
                for (start, midpoint, target) in self
                    .start
                    .as_slice()
                    .iter()
                    .zip(midpoint.as_slice())
                    .zip(self.target.as_slice())
                    .map(|((start, midpoint), target)| (*start, *midpoint, *target))
                {
                    let expected = start + (target - start) * 0.5;
                    if (midpoint - expected).abs() > 1e-9 * expected.abs().max(1.0) {
                        return Err(BenchmarkError::new(
                            "interpolated midpoint did not match the independent calculation",
                        ));
                    }
                }
                Ok(())
            }
        }
    }
}

fn expected_vector(
    left: &Vector,
    right: &Vector,
    operation: VectorOperation,
) -> Result<Expected, BenchmarkError> {
    Ok(match operation {
        VectorOperation::Add => Expected::Vector(left.add(right).map_err(math_error)?),
        VectorOperation::Subtract => Expected::Vector(left.subtract(right).map_err(math_error)?),
        VectorOperation::Scale => Expected::Vector(left.scale(0.5).map_err(math_error)?),
        VectorOperation::Dot => Expected::Scalar(left.dot(right).map_err(math_error)?),
        VectorOperation::Norm => Expected::Scalar(left.norm().map_err(math_error)?),
    })
}

fn math_error(error: MathError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register mathematics workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(VectorWorkload)?;
    registry.register(PointWorkload)?;
    Ok(())
}
