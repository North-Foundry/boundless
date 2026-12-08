//! Axis and position infrastructure workloads.

use std::hint::black_box;
use std::sync::OnceLock;

use boundless_sdk::{AxisError, AxisSpace, DistanceMode, Position};

use super::common;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

#[derive(Clone, Copy)]
enum AxisOperation {
    SpaceBuild,
    PositionConstruct,
    PositionClone,
    AxisLookup,
    TargetAbsolute,
    TargetIncremental,
    Compatibility,
}

/// Axis infrastructure workload with one selected operation.
pub struct AxesWorkload {
    operation: AxisOperation,
    id: &'static str,
}

impl BenchmarkWorkload for AxesWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTORS: OnceLock<Vec<WorkloadDescriptor>> = OnceLock::new();
        let descriptors = DESCRIPTORS.get_or_init(|| {
            vec![
                descriptor(
                    "axes.space.build",
                    "Axis space construction",
                    "Builds a dynamically named axis space.",
                    AxisOperation::SpaceBuild,
                ),
                descriptor(
                    "axes.position.construct",
                    "Position construction",
                    "Binds validated coordinates to an axis space.",
                    AxisOperation::PositionConstruct,
                ),
                descriptor(
                    "axes.position.clone",
                    "Position cloning",
                    "Clones an owned multi-axis position.",
                    AxisOperation::PositionClone,
                ),
                descriptor(
                    "axes.axis.lookup",
                    "Axis lookup",
                    "Resolves an axis name and identifier.",
                    AxisOperation::AxisLookup,
                ),
                descriptor(
                    "axes.target.absolute",
                    "Absolute target resolution",
                    "Resolves partial absolute targets.",
                    AxisOperation::TargetAbsolute,
                ),
                descriptor(
                    "axes.target.incremental",
                    "Incremental target resolution",
                    "Resolves partial incremental targets.",
                    AxisOperation::TargetIncremental,
                ),
                descriptor(
                    "axes.compatibility",
                    "Position compatibility",
                    "Compares complete ordered axis definitions.",
                    AxisOperation::Compatibility,
                ),
            ]
        });
        descriptors
            .iter()
            .find(|descriptor| descriptor.id == self.id)
            .expect("axis descriptor is registered")
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let count = common::axis_count(parameters)?;
        let unit = common::text(parameters, "unit", "linear");
        let space = common::axis_space(count, unit)?;
        let start = space
            .position(common::coordinates(count, 0.0))
            .map_err(axis_error)?;
        let targets = vec![
            boundless_sdk::AxisTarget::new(common::axis_name(0), 25.0),
            boundless_sdk::AxisTarget::new(common::axis_name(count - 1), -15.0),
        ];
        Ok(Box::new(PreparedAxes {
            operation: self.operation,
            space,
            other_space: common::axis_space(count, unit)?,
            start,
            targets,
            count,
        }))
    }
}

struct PreparedAxes {
    operation: AxisOperation,
    space: AxisSpace,
    other_space: AxisSpace,
    start: Position,
    targets: Vec<boundless_sdk::AxisTarget>,
    count: usize,
}

impl PreparedWorkload for PreparedAxes {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            AxisOperation::SpaceBuild => {
                black_box(common::axis_space(self.count, "linear")?);
            }
            AxisOperation::PositionConstruct => {
                black_box(
                    self.space
                        .position(self.start.as_slice().to_vec())
                        .map_err(axis_error)?,
                );
            }
            AxisOperation::PositionClone => {
                black_box(self.start.clone());
            }
            AxisOperation::AxisLookup => {
                let name = common::axis_name(self.count - 1);
                let id = self.space.axis_id(&name).map_err(axis_error)?;
                black_box(self.space.axis(id).map_err(axis_error)?);
            }
            AxisOperation::TargetAbsolute => {
                black_box(
                    boundless_sdk::resolve_axis_targets(
                        &self.start,
                        &self.targets,
                        DistanceMode::Absolute,
                    )
                    .map_err(|error| BenchmarkError::new(error.to_string()))?,
                );
            }
            AxisOperation::TargetIncremental => {
                black_box(
                    boundless_sdk::resolve_axis_targets(
                        &self.start,
                        &self.targets,
                        DistanceMode::Incremental,
                    )
                    .map_err(|error| BenchmarkError::new(error.to_string()))?,
                );
            }
            AxisOperation::Compatibility => {
                black_box(self.space.is_compatible(&self.other_space));
            }
        }
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        match self.operation {
            AxisOperation::SpaceBuild => {
                if self.space.dimension() == self.count
                    && self.space.is_compatible(&self.other_space)
                {
                    Ok(())
                } else {
                    Err(BenchmarkError::new(
                        "axis space dimension or compatibility changed",
                    ))
                }
            }
            AxisOperation::PositionConstruct | AxisOperation::PositionClone => {
                if self.start.axis_space().is_compatible(&self.space) {
                    Ok(())
                } else {
                    Err(BenchmarkError::new("position axis space changed"))
                }
            }
            AxisOperation::AxisLookup => {
                let name = common::axis_name(self.count - 1);
                let id = self.space.axis_id(&name).map_err(axis_error)?;
                if id.index() == self.count - 1 {
                    Ok(())
                } else {
                    Err(BenchmarkError::new(
                        "axis lookup returned the wrong identifier",
                    ))
                }
            }
            AxisOperation::TargetAbsolute => {
                let resolved = boundless_sdk::resolve_axis_targets(
                    &self.start,
                    &self.targets,
                    DistanceMode::Absolute,
                )
                .map_err(|error| BenchmarkError::new(error.to_string()))?;
                if resolved
                    .coordinate(&common::axis_name(0))
                    .map_err(axis_error)?
                    == 25.0
                {
                    Ok(())
                } else {
                    Err(BenchmarkError::new("absolute target was not applied"))
                }
            }
            AxisOperation::TargetIncremental => {
                let resolved = boundless_sdk::resolve_axis_targets(
                    &self.start,
                    &self.targets,
                    DistanceMode::Incremental,
                )
                .map_err(|error| BenchmarkError::new(error.to_string()))?;
                let expected = self
                    .start
                    .coordinate(&common::axis_name(0))
                    .map_err(axis_error)?
                    + 25.0;
                if resolved
                    .coordinate(&common::axis_name(0))
                    .map_err(axis_error)?
                    == expected
                {
                    Ok(())
                } else {
                    Err(BenchmarkError::new("incremental target was not applied"))
                }
            }
            AxisOperation::Compatibility => {
                if self.space.is_compatible(&self.other_space)
                    && !self
                        .space
                        .is_compatible(&common::axis_space(self.count + 1, "linear")?)
                {
                    Ok(())
                } else {
                    Err(BenchmarkError::new("compatibility comparison changed"))
                }
            }
        }
    }
}

fn descriptor(
    id: &'static str,
    title: &'static str,
    description: &'static str,
    operation: AxisOperation,
) -> WorkloadDescriptor {
    let _ = operation;
    WorkloadDescriptor::new(
        id,
        1,
        title,
        description,
        BenchmarkCategory::Axes,
        vec![
            ParameterSpec::required("axis_count", ParameterKind::Integer),
            ParameterSpec::optional("unit", ParameterKind::Text),
        ],
    )
}

fn axis_error(error: AxisError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register axis infrastructure workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    for (operation, id) in [
        (AxisOperation::SpaceBuild, "axes.space.build"),
        (AxisOperation::PositionConstruct, "axes.position.construct"),
        (AxisOperation::PositionClone, "axes.position.clone"),
        (AxisOperation::AxisLookup, "axes.axis.lookup"),
        (AxisOperation::TargetAbsolute, "axes.target.absolute"),
        (AxisOperation::TargetIncremental, "axes.target.incremental"),
        (AxisOperation::Compatibility, "axes.compatibility"),
    ] {
        registry.register(AxesWorkload { operation, id })?;
    }
    Ok(())
}
