//! Paired owned and prepared motion sampling and execution workloads.

mod execution;
mod fixtures;
mod observation;
mod sampling;
mod scenarios;

use boundless_sdk::{
    AxisSpace, CircularPath, CommandedVelocity, LinearPath, MotionProfileGenerator, Position,
    ProgressConstraints,
};
use boundless_standard::SCurveMotionLaw;

use crate::registry::{BenchmarkError, BenchmarkParameters, BenchmarkRegistry, RegistryError};
use crate::workloads::common;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Interface {
    Owned,
    Prepared,
}

impl Interface {
    /**
     * Resolve the SDK interface selected by the definition.
     */
    fn parse(parameters: &BenchmarkParameters) -> Result<Self, BenchmarkError> {
        match parameters.text("interface") {
            Some("owned") => Ok(Self::Owned),
            Some("prepared") => Ok(Self::Prepared),
            _ => Err(BenchmarkError::new("interface must be owned or prepared")),
        }
    }
}

/**
 * Fit the standard seven-phase reference with a positive jerk ramp ending at 100 ms.
 */
fn s_curve_profile() -> Result<Box<dyn boundless_sdk::MotionProfile>, BenchmarkError> {
    let limits =
        ProgressConstraints::new(Some(0.5), Some(1.0), Some(1.0), Some(10.0)).map_err(error)?;
    SCurveMotionLaw.generate(&limits).map_err(error)
}

/**
 * Create a line that moves all configured axes with alternating directions.
 */
fn affine_path(space: &AxisSpace, index: usize) -> Result<LinearPath, BenchmarkError> {
    LinearPath::new(
        affine_position(space, index)?,
        affine_position(space, index + 1)?,
    )
    .map_err(error)
}

/**
 * Compute a waypoint in the connected benchmark chain.
 */
fn affine_position(space: &AxisSpace, index: usize) -> Result<Position, BenchmarkError> {
    space
        .position(
            (0..space.dimension())
                .map(|axis| {
                    let sign = if axis % 2 == 0 { 1.0 } else { -1.0 };
                    sign * (axis + 1) as f64 * 4.0 * index as f64
                })
                .collect::<Vec<_>>(),
        )
        .map_err(error)
}

/**
 * Build a right-angle circular fillet in the first two axes of the space.
 */
fn arc_path(space: &AxisSpace) -> Result<(Position, CircularPath, Position), BenchmarkError> {
    if space.dimension() < 2 {
        return Err(BenchmarkError::new(
            "circular motion requires at least two axes",
        ));
    }
    let position = |x, y| {
        let mut coordinates = vec![0.0; space.dimension()];
        coordinates[0] = x;
        coordinates[1] = y;
        space.position(coordinates).map_err(error)
    };
    let start = position(0.0, 0.0)?;
    let end = position(4.0, 4.0)?;
    let corner = position(4.0, 0.0)?;
    let arc = CircularPath::fillet(&start, &corner, &end, 0.25, 1.0).map_err(error)?;
    Ok((start, arc, end))
}

/**
 * Compare the public diagnostics independent of the velocity storage representation.
 */
fn same_velocity(left: Option<&CommandedVelocity>, right: Option<&CommandedVelocity>) -> bool {
    left.map(|velocity| (velocity.axis_velocities(), velocity.path_velocity()))
        == right.map(|velocity| (velocity.axis_velocities(), velocity.path_velocity()))
}

/**
 * Preserve fixture and SDK error details on the failure path.
 */
fn error(error: impl std::fmt::Display) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register the versioned sampling and tick comparisons.
 */
pub(super) fn register(registry: &mut BenchmarkRegistry) -> Result<(), RegistryError> {
    registry.register(sampling::SamplingWorkload)?;
    registry.register(execution::ExecutionWorkload)
}
