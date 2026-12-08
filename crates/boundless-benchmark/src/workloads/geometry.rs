//! Geometry, cursor, and trajectory workloads.

use std::hint::black_box;
use std::sync::OnceLock;
use std::time::Duration;

use boundless_sdk::{
    AxisUnit, CursorStep, LinearPath, Path, PathCursor, Position, Scalar, Trajectory,
    TrajectoryBuilder, TrajectoryCursor, euclidean_linear_length,
};
use boundless_standard::EuclideanMetric;

use super::common;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

#[derive(Clone, Copy)]
enum LinearOperation {
    Construct,
    Length,
    Sample,
}

#[derive(Clone, Copy)]
enum CursorOperation {
    Advance,
    Reverse,
}

#[derive(Clone, Copy)]
enum TrajectoryOperation {
    Build,
    Traverse,
}

/// Linear path construction, measurement, and sampling.
pub struct LinearGeometryWorkload;
/// Path cursor advancement and reversal.
pub struct CursorWorkload;
/// Multi-segment trajectory construction and traversal.
pub struct TrajectoryWorkload;

impl BenchmarkWorkload for LinearGeometryWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "geometry.linear",
                1,
                "Linear path",
                "Measures construction, length, or sampling of an affine path.",
                BenchmarkCategory::Geometry,
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("operation", ParameterKind::Text),
                    ParameterSpec::optional("progress", ParameterKind::Float),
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
        let count = common::axis_count(parameters)?;
        let operation = match common::text(parameters, "operation", "") {
            "construct" => LinearOperation::Construct,
            "length" => LinearOperation::Length,
            "sample" => LinearOperation::Sample,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported linear operation {other:?}"
                )));
            }
        };
        let progress = parameters.float("progress").unwrap_or(0.5);
        if !(0.0..=1.0).contains(&progress) {
            return Err(BenchmarkError::new("progress must be within [0, 1]"));
        }
        let space = common::axis_space(count, "linear")?;
        let start = space
            .position(common::coordinates(count, 0.0))
            .map_err(axis_error)?;
        let target = space
            .position(common::target_coordinates(start.as_slice()))
            .map_err(axis_error)?;
        let path = LinearPath::new(start.clone(), target.clone()).map_err(motion_error)?;
        let length = euclidean_linear_length(&start, &target)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        Ok(Box::new(PreparedLinearGeometry {
            operation,
            start,
            target,
            path,
            progress,
            buffer: vec![0.0; count],
            expected_length: length.value(),
        }))
    }
}

struct PreparedLinearGeometry {
    operation: LinearOperation,
    start: Position,
    target: Position,
    path: LinearPath,
    progress: Scalar,
    buffer: Vec<Scalar>,
    expected_length: Scalar,
}

impl PreparedWorkload for PreparedLinearGeometry {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            LinearOperation::Construct => {
                black_box(
                    LinearPath::new(self.start.clone(), self.target.clone())
                        .map_err(motion_error)?,
                );
            }
            LinearOperation::Length => {
                black_box(
                    euclidean_linear_length(&self.start, &self.target)
                        .map_err(|error| BenchmarkError::new(error.to_string()))?,
                );
            }
            LinearOperation::Sample => {
                self.path
                    .sample(self.progress, &mut self.buffer)
                    .map_err(motion_error)?;
                black_box(&self.buffer);
            }
        }
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let length = euclidean_linear_length(&self.start, &self.target)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        if length.value() <= 0.0 || length.value().to_bits() != self.expected_length.to_bits() {
            return Err(BenchmarkError::new("linear path length changed"));
        }
        if self.operation as u8 == LinearOperation::Sample as u8 {
            let mut expected = vec![0.0; self.start.as_slice().len()];
            for (index, (start, target)) in self
                .start
                .as_slice()
                .iter()
                .zip(self.target.as_slice())
                .enumerate()
            {
                expected[index] = start + (target - start) * self.progress;
            }
            for (actual, expected) in self.buffer.iter().zip(&expected) {
                if (actual - expected).abs() > 1e-9 * expected.abs().max(1.0) {
                    return Err(BenchmarkError::new(
                        "sampled path coordinate did not match independent interpolation",
                    ));
                }
            }
        }
        Ok(())
    }
}

impl BenchmarkWorkload for CursorWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "geometry.cursor",
                1,
                "Path cursor",
                "Measures signed distance advancement along an affine path.",
                BenchmarkCategory::Geometry,
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("operation", ParameterKind::Text),
                ],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let count = common::axis_count(parameters)?;
        let operation = match common::text(parameters, "operation", "") {
            "advance" => CursorOperation::Advance,
            "reverse" => CursorOperation::Reverse,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported cursor operation {other:?}"
                )));
            }
        };
        let space = common::axis_space(count, "linear")?;
        let start = space.position(vec![0.0; count]).map_err(axis_error)?;
        let target = space
            .position(
                (0..count)
                    .map(|index| (index as Scalar + 1.0) * 1000.0)
                    .collect::<Vec<_>>(),
            )
            .map_err(axis_error)?;
        let path = LinearPath::new(start, target).map_err(motion_error)?;
        let cursor = PathCursor::new(path, EuclideanMetric)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        let unit = cursor.length().unit().clone();
        let mut prepared = PreparedCursor {
            cursor,
            operation,
            unit,
            tick: settings.tick(),
            last_step: None,
        };
        if matches!(operation, CursorOperation::Reverse) {
            let length = prepared.cursor.length().value();
            prepared
                .cursor
                .advance(length, &prepared.unit, Duration::from_secs(1))
                .map_err(cursor_error)?;
        }
        Ok(Box::new(prepared))
    }
}

struct PreparedCursor {
    cursor: PathCursor<'static>,
    operation: CursorOperation,
    unit: AxisUnit,
    tick: Duration,
    last_step: Option<CursorStep>,
}

impl PreparedWorkload for PreparedCursor {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let velocity = match self.operation {
            CursorOperation::Advance => 50.0,
            CursorOperation::Reverse => -50.0,
        };
        let step = self
            .cursor
            .advance(velocity, &self.unit, self.tick)
            .map_err(cursor_error)?;
        self.last_step = Some(step);
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let step = self
            .last_step
            .as_ref()
            .ok_or_else(|| BenchmarkError::new("cursor operation did not run"))?;
        if step.position().axis_space().dimension() == 0 {
            return Err(BenchmarkError::new("cursor produced an empty position"));
        }
        if self.cursor.progress().is_nan() {
            return Err(BenchmarkError::new("cursor progress is not finite"));
        }
        Ok(())
    }
}

impl BenchmarkWorkload for TrajectoryWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "geometry.trajectory",
                1,
                "Trajectory",
                "Measures multi-segment construction and traversal.",
                BenchmarkCategory::Geometry,
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("operation", ParameterKind::Text),
                    ParameterSpec::optional("segments", ParameterKind::Integer),
                ],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let count = common::axis_count(parameters)?;
        let segments = usize::try_from(parameters.integer("segments").unwrap_or(8))
            .ok()
            .filter(|segments| (1..=1024).contains(segments))
            .ok_or_else(|| BenchmarkError::new("segments must be between 1 and 1024"))?;
        let operation = match common::text(parameters, "operation", "") {
            "build" => TrajectoryOperation::Build,
            "traverse" => TrajectoryOperation::Traverse,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported trajectory operation {other:?}"
                )));
            }
        };
        let space = common::axis_space(count, "linear")?;
        let paths = trajectory_paths(&space, count, segments)?;
        let trajectory = build_trajectory(&paths)?;
        let unit = trajectory.length().unit().clone();
        let mut cursor = TrajectoryCursor::new(trajectory);
        if matches!(operation, TrajectoryOperation::Traverse) {
            // Start inside the second segment so the measured advance crosses a corner.
            let first = cursor.length().value() / segments as Scalar;
            cursor
                .advance(first * 1.2, &unit, Duration::from_secs(1))
                .map_err(cursor_error)?;
        }
        Ok(Box::new(PreparedTrajectory {
            operation,
            space,
            count,
            segments,
            paths,
            cursor,
            unit,
            tick: settings.tick(),
            last_step: None,
        }))
    }
}

struct PreparedTrajectory {
    operation: TrajectoryOperation,
    space: boundless_sdk::AxisSpace,
    count: usize,
    segments: usize,
    paths: Vec<LinearPath>,
    cursor: TrajectoryCursor,
    unit: AxisUnit,
    tick: Duration,
    last_step: Option<CursorStep>,
}

impl PreparedWorkload for PreparedTrajectory {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            TrajectoryOperation::Build => {
                black_box(build_trajectory(&self.paths)?);
            }
            TrajectoryOperation::Traverse => {
                let length = self.cursor.length().value();
                let velocity = (length / self.segments as Scalar) * 20.0;
                let step = self
                    .cursor
                    .advance(velocity, &self.unit, self.tick)
                    .map_err(cursor_error)?;
                self.last_step = Some(step);
            }
        }
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.paths.len() != self.segments {
            return Err(BenchmarkError::new("trajectory segment count changed"));
        }
        if matches!(self.operation, TrajectoryOperation::Traverse) {
            let step = self
                .last_step
                .as_ref()
                .ok_or_else(|| BenchmarkError::new("trajectory traversal did not run"))?;
            if step
                .position()
                .as_slice()
                .iter()
                .any(|coordinate| !coordinate.is_finite())
            {
                return Err(BenchmarkError::new(
                    "trajectory produced a nonfinite coordinate",
                ));
            }
            if self.cursor.active_segment() >= self.segments {
                return Err(BenchmarkError::new(
                    "trajectory active segment is out of range",
                ));
            }
        } else if self.space.dimension() != self.count {
            return Err(BenchmarkError::new("trajectory axis space changed"));
        }
        Ok(())
    }
}

fn trajectory_paths(
    space: &boundless_sdk::AxisSpace,
    count: usize,
    segments: usize,
) -> Result<Vec<LinearPath>, BenchmarkError> {
    let mut paths = Vec::with_capacity(segments);
    let mut current = vec![0.0; count];
    for _ in 0..segments {
        let start = space.position(current.clone()).map_err(axis_error)?;
        let next = current
            .iter()
            .enumerate()
            .map(|(index, coordinate)| coordinate + (index as Scalar + 1.0) * 5.0)
            .collect::<Vec<_>>();
        let target = space.position(next.clone()).map_err(axis_error)?;
        current = next;
        paths.push(LinearPath::new(start, target).map_err(motion_error)?);
    }
    Ok(paths)
}

fn build_trajectory(paths: &[LinearPath]) -> Result<Trajectory, BenchmarkError> {
    let mut builder = TrajectoryBuilder::new(EuclideanMetric);
    for path in paths {
        builder.push(path.clone()).map_err(cursor_error)?;
    }
    builder.build().map_err(cursor_error)
}

fn axis_error(error: boundless_sdk::AxisError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

fn motion_error(error: boundless_sdk::MotionError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

fn cursor_error(error: boundless_sdk::CursorError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register geometry workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(LinearGeometryWorkload)?;
    registry.register(CursorWorkload)?;
    registry.register(TrajectoryWorkload)?;
    Ok(())
}
