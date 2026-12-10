//! Explicit simulation and trace-export workloads.

use std::hint::black_box;
use std::path::PathBuf;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Duration;

use boundless_sdk::{AxisTarget, MotionExecutor, MotionTiming, Position, Scalar};
use boundless_sim::{Simulation, Trace, drive_executor};
use boundless_standard::LinearMovement;

use super::common;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadDetails, WorkloadSettings,
};

/// Generic executor-driven simulation through the public observer.
pub struct GenericSimulationWorkload;
/// Trace collection and CSV export.
pub struct TraceSimulationWorkload;

static TEMP_COUNTER: AtomicUsize = AtomicUsize::new(0);

impl BenchmarkWorkload for GenericSimulationWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "simulation.generic",
                1,
                "Generic executor simulation",
                "Measures bounded executor observation without trace serialization.",
                BenchmarkCategory::Simulation,
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::optional("movements", ParameterKind::Integer),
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
        let movements = usize::try_from(parameters.integer("movements").unwrap_or(4))
            .ok()
            .filter(|movements| (1..=1024).contains(movements))
            .ok_or_else(|| BenchmarkError::new("movements must be between 1 and 1024"))?;
        let space = common::axis_space(count, "linear")?;
        let mut executor = MotionExecutor::new(
            space
                .position(vec![0.0; count])
                .map_err(|error| BenchmarkError::new(error.to_string()))?,
        )
        .map_err(|error| BenchmarkError::new(error.to_string()))?;
        let mut logical = Duration::ZERO;
        let mut target = vec![0.0; count];
        for index in 0..movements {
            target = (0..count)
                .map(|axis| {
                    let sign = if (index + axis) % 2 == 0 { 1.0 } else { -1.0 };
                    sign * (index as Scalar + axis as Scalar + 1.0) * 5.0
                })
                .collect();
            let duration = Duration::from_millis(10);
            executor
                .enqueue(
                    LinearMovement::builder()
                        .targets(
                            target
                                .iter()
                                .enumerate()
                                .map(|(axis, value)| {
                                    AxisTarget::new(common::axis_name(axis), *value)
                                })
                                .collect::<Vec<_>>(),
                        )
                        .timing(MotionTiming::Duration(duration))
                        .build()
                        .map_err(|error| BenchmarkError::new(error.to_string()))?,
                )
                .map_err(|error| BenchmarkError::new(error.to_string()))?;
            logical += duration;
        }
        executor
            .start()
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        Ok(Box::new(PreparedGenericSimulation {
            executor: Some(executor),
            expected: space
                .position(target)
                .map_err(|error| BenchmarkError::new(error.to_string()))?,
            logical,
            cycle: settings.tick(),
            max_ticks: usize::try_from(logical.as_millis() / settings.tick().as_millis().max(1))
                .unwrap_or(1)
                + 64,
            outcome: None,
            observed_ticks: 0,
        }))
    }
}

struct PreparedGenericSimulation {
    executor: Option<MotionExecutor<'static>>,
    expected: Position,
    logical: Duration,
    cycle: Duration,
    max_ticks: usize,
    outcome: Option<boundless_sim::RunOutcome>,
    observed_ticks: u64,
}

impl PreparedWorkload for PreparedGenericSimulation {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let executor = self
            .executor
            .as_mut()
            .ok_or_else(|| BenchmarkError::new("simulation executor was consumed"))?;
        if self.outcome.is_some() {
            return Err(BenchmarkError::new(
                "generic simulation can run only once per fixture",
            ));
        }
        let max_ticks = std::num::NonZeroUsize::new(self.max_ticks)
            .ok_or_else(|| BenchmarkError::new("tick limit must be positive"))?;
        let mut observed = 0u64;
        let outcome = drive_executor(executor, self.cycle, max_ticks, |_| observed += 1)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        self.observed_ticks = observed;
        self.outcome = Some(outcome);
        black_box(observed);
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let Some(outcome) = &self.outcome else {
            return Ok(());
        };
        if !outcome.is_complete() {
            return Err(BenchmarkError::new("generic simulation did not complete"));
        }
        if outcome.snapshot().commanded_position() != &self.expected {
            return Err(BenchmarkError::new(
                "generic simulation final position changed",
            ));
        }
        Ok(())
    }

    fn motion_duration_per_operation_ns(&self) -> Option<u64> {
        u64::try_from(self.logical.as_nanos()).ok()
    }

    fn details(&self) -> Option<WorkloadDetails> {
        Some(WorkloadDetails {
            logical_motion_ns: u64::try_from(self.logical.as_nanos()).ok(),
            executor_ticks: Some(self.observed_ticks),
            completed_primitives: None,
            final_position: Some(self.expected.as_slice().to_vec()),
            note: Some("generic executor observation".to_owned()),
            ..WorkloadDetails::default()
        })
    }

    fn operation_limit(&self) -> Option<u64> {
        Some(1)
    }
}

impl BenchmarkWorkload for TraceSimulationWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "simulation.trace",
                1,
                "Simulation trace",
                "Measures trace collection or trace CSV serialization separately.",
                BenchmarkCategory::Simulation,
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("operation", ParameterKind::Text),
                    ParameterSpec::optional("movements", ParameterKind::Integer),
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
            "run" => TraceOperation::Run,
            "export" => TraceOperation::Export,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported trace operation {other:?}"
                )));
            }
        };
        let movements = usize::try_from(parameters.integer("movements").unwrap_or(4))
            .ok()
            .filter(|movements| (1..=256).contains(movements))
            .ok_or_else(|| BenchmarkError::new("movements must be between 1 and 256"))?;
        let space = common::axis_space(count, "linear")?;
        let mut simulation = Simulation::builder()
            .axis_space(space.clone())
            .initial_position(vec![0.0; count])
            .cycle_time(settings.tick())
            .build()
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        let mut target = vec![0.0; count];
        for index in 0..movements {
            target = (0..count)
                .map(|axis| (index as Scalar + 1.0) * (axis as Scalar + 1.0) * 2.0)
                .collect();
            simulation
                .move_linear(target.clone(), Duration::from_millis(10))
                .map_err(|error| BenchmarkError::new(error.to_string()))?;
        }
        let expected = space
            .position(target)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        let mut prepared = PreparedTrace {
            operation,
            simulation: Some(simulation),
            trace: None,
            expected,
            path: unique_export_path(),
        };
        if matches!(operation, TraceOperation::Export) {
            let trace = prepared
                .simulation
                .as_ref()
                .expect("simulation is present")
                .run()
                .map_err(|error| BenchmarkError::new(error.to_string()))?;
            prepared.trace = Some(trace);
        }
        Ok(Box::new(prepared))
    }
}

#[derive(Clone, Copy)]
enum TraceOperation {
    Run,
    Export,
}

struct PreparedTrace {
    operation: TraceOperation,
    simulation: Option<Simulation>,
    trace: Option<Trace>,
    expected: Position,
    path: PathBuf,
}

impl PreparedWorkload for PreparedTrace {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            TraceOperation::Run => {
                let simulation = self
                    .simulation
                    .as_ref()
                    .ok_or_else(|| BenchmarkError::new("simulation was consumed"))?;
                let trace = simulation
                    .run()
                    .map_err(|error| BenchmarkError::new(error.to_string()))?;
                black_box(trace.samples().len());
                self.trace = Some(trace);
            }
            TraceOperation::Export => {
                let trace = self
                    .trace
                    .as_ref()
                    .ok_or_else(|| BenchmarkError::new("trace was not prepared"))?;
                trace
                    .export_csv_with_overwrite(&self.path, true)
                    .map_err(|error| BenchmarkError::new(error.to_string()))?;
            }
        }
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let trace = self
            .trace
            .as_ref()
            .ok_or_else(|| BenchmarkError::new("trace was not produced"))?;
        if trace.samples().len() != trace.metadata().sample_count() || trace.samples().len() < 2 {
            return Err(BenchmarkError::new("trace sample count is inconsistent"));
        }
        let Some(last) = trace.samples().last() else {
            return Err(BenchmarkError::new("trace has no samples"));
        };
        if last.coordinates() != self.expected.as_slice() {
            return Err(BenchmarkError::new("trace final position changed"));
        }
        if matches!(self.operation, TraceOperation::Export) && !self.path.is_file() {
            return Err(BenchmarkError::new("trace CSV was not written"));
        }
        Ok(())
    }

    fn motion_duration_per_operation_ns(&self) -> Option<u64> {
        self.trace
            .as_ref()
            .map(|trace| trace.metadata().duration_ns())
    }

    fn details(&self) -> Option<WorkloadDetails> {
        let trace = self.trace.as_ref()?;
        Some(WorkloadDetails {
            logical_motion_ns: Some(trace.metadata().duration_ns()),
            executor_ticks: Some(trace.metadata().sample_count() as u64),
            completed_primitives: Some(trace.metadata().movement_count() as u64),
            final_position: trace
                .samples()
                .last()
                .map(|sample| sample.coordinates().to_vec()),
            note: Some("trace collection or CSV export".to_owned()),
            ..WorkloadDetails::default()
        })
    }
}

impl Drop for PreparedTrace {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
        let mut metadata = self.path.clone();
        metadata.set_file_name(format!(
            "{}.meta.json",
            self.path
                .file_stem()
                .map(|stem| stem.to_string_lossy().into_owned())
                .unwrap_or_else(|| "trace".to_owned())
        ));
        let _ = std::fs::remove_file(metadata);
    }
}

fn unique_export_path() -> PathBuf {
    std::env::temp_dir().join(format!(
        "boundless-benchmark-trace-{}-{}.csv",
        std::process::id(),
        TEMP_COUNTER.fetch_add(1, Ordering::SeqCst)
    ))
}

/**
 * Register simulation workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(GenericSimulationWorkload)?;
    registry.register(TraceSimulationWorkload)?;
    Ok(())
}
