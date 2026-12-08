//! Planning and kinematic constraint workloads.

use std::hint::black_box;
use std::sync::OnceLock;
use std::time::Duration;

use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, FeedRate, MotionPlanner, MotionTiming, Position,
    Scalar,
};
use boundless_standard::TrapezoidalProfileGenerator;

use super::common;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};
use crate::workloads::profiles::SinusoidalGenerator;

/// Explicit-duration or feed-programmed linear planning.
pub struct LinearPlanningWorkload;
/// Constrained planning with per-axis limits and a profile generator.
pub struct ConstrainedPlanningWorkload;

impl BenchmarkWorkload for LinearPlanningWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "planning.linear",
                1,
                "Linear planning",
                "Measures linear path planning with an explicit duration or feed.",
                BenchmarkCategory::Planning,
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("timing", ParameterKind::Text),
                    ParameterSpec::optional("stationary_axes", ParameterKind::Integer),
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
        let stationary = usize::try_from(parameters.integer("stationary_axes").unwrap_or(0))
            .unwrap_or(0)
            .min(count.saturating_sub(1));
        let space = common::axis_space(count, "linear")?;
        let start_coordinates = common::coordinates(count, 0.0);
        let mut target_coordinates = common::target_coordinates(&start_coordinates);
        target_coordinates[..stationary].copy_from_slice(&start_coordinates[..stationary]);
        let start = space.position(start_coordinates).map_err(axis_error)?;
        let target = space.position(target_coordinates).map_err(axis_error)?;
        let timing = match common::text(parameters, "timing", "duration") {
            "duration" => MotionTiming::Duration(Duration::from_secs(1)),
            "feed" => MotionTiming::FeedRate(
                FeedRate::millimeters_per_second(60.0)
                    .map_err(|error| BenchmarkError::new(error.to_string()))?,
            ),
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported planning timing {other:?}"
                )));
            }
        };
        Ok(Box::new(PreparedLinearPlanning {
            planner: MotionPlanner::new(),
            start,
            target,
            timing,
        }))
    }
}

struct PreparedLinearPlanning {
    planner: MotionPlanner,
    start: Position,
    target: Position,
    timing: MotionTiming,
}

impl PreparedWorkload for PreparedLinearPlanning {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        black_box(
            self.planner
                .plan_linear(self.start.clone(), self.target.clone(), self.timing)
                .map_err(|error| BenchmarkError::new(error.to_string()))?,
        );
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let movement = self
            .planner
            .plan_linear(self.start.clone(), self.target.clone(), self.timing)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        if movement.duration().is_zero()
            || movement.start() != &self.start
            || movement.target() != &self.target
        {
            return Err(BenchmarkError::new(
                "planned movement endpoints or duration changed",
            ));
        }
        Ok(())
    }
}

impl BenchmarkWorkload for ConstrainedPlanningWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "planning.constrained",
                1,
                "Constrained linear planning",
                "Projects per-axis limits and generates a standard or custom profile.",
                BenchmarkCategory::Planning,
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("limits", ParameterKind::Text),
                    ParameterSpec::required("generator", ParameterKind::Text),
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
        let space = common::axis_space(count, "linear")?;
        let start = space
            .position(common::coordinates(count, 0.0))
            .map_err(axis_error)?;
        let target = space
            .position(common::target_coordinates(start.as_slice()))
            .map_err(axis_error)?;
        let differing = common::text(parameters, "limits", "equal") == "differing";
        let mut builder = AxisKinematicLimits::builder(space.clone());
        for index in 0..count {
            let scale = if differing {
                1.0 + index as Scalar * 0.25
            } else {
                1.0
            };
            let limit = AxisKinematicLimit::default()
                .with_velocity(120.0 * scale)
                .and_then(|limit| limit.with_acceleration(1500.0 * scale))
                .and_then(|limit| limit.with_deceleration(1500.0 * scale))
                .map_err(|error| BenchmarkError::new(error.to_string()))?;
            builder = builder.axis(common::axis_name(index), limit);
        }
        let limits = builder
            .build()
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        let generator = match common::text(parameters, "generator", "standard") {
            "standard" => GeneratorChoice::Standard(TrapezoidalProfileGenerator),
            "custom" => GeneratorChoice::Custom(SinusoidalGenerator),
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported generator {other:?}"
                )));
            }
        };
        Ok(Box::new(PreparedConstrainedPlanning {
            planner: MotionPlanner::new(),
            start,
            target,
            feed: FeedRate::millimeters_per_second(60.0)
                .map_err(|error| BenchmarkError::new(error.to_string()))?,
            limits,
            generator,
        }))
    }
}

enum GeneratorChoice {
    Standard(TrapezoidalProfileGenerator),
    Custom(SinusoidalGenerator),
}

struct PreparedConstrainedPlanning {
    planner: MotionPlanner,
    start: Position,
    target: Position,
    feed: FeedRate,
    limits: AxisKinematicLimits,
    generator: GeneratorChoice,
}

impl PreparedWorkload for PreparedConstrainedPlanning {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let movement = match &self.generator {
            GeneratorChoice::Standard(generator) => self.planner.plan_linear_constrained(
                self.start.clone(),
                self.target.clone(),
                self.feed,
                &self.limits,
                generator,
            ),
            GeneratorChoice::Custom(generator) => self.planner.plan_linear_constrained(
                self.start.clone(),
                self.target.clone(),
                self.feed,
                &self.limits,
                generator,
            ),
        }
        .map_err(|error| BenchmarkError::new(error.to_string()))?;
        black_box(movement.duration());
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let movement = match &self.generator {
            GeneratorChoice::Standard(generator) => self.planner.plan_linear_constrained(
                self.start.clone(),
                self.target.clone(),
                self.feed,
                &self.limits,
                generator,
            ),
            GeneratorChoice::Custom(generator) => self.planner.plan_linear_constrained(
                self.start.clone(),
                self.target.clone(),
                self.feed,
                &self.limits,
                generator,
            ),
        }
        .map_err(|error| BenchmarkError::new(error.to_string()))?;
        if movement.duration().is_zero() || movement.profile().duration() != movement.duration() {
            return Err(BenchmarkError::new(
                "constrained movement duration is invalid",
            ));
        }
        Ok(())
    }
}

fn axis_error(error: boundless_sdk::AxisError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register planning workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(LinearPlanningWorkload)?;
    registry.register(ConstrainedPlanningWorkload)?;
    Ok(())
}
