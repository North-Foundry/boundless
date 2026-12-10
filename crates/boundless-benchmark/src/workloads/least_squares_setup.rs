//! Mathematical solver and workspace construction workloads.

use std::hint::black_box;

use boundless_math::{LeastSquaresSolver, LeastSquaresWorkspace, Scalar, WorkspaceRequirements};

use super::solver_choice::SolverChoice;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkRegistry, BenchmarkWorkload,
    ParameterKind, ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadDetails,
    WorkloadSettings,
};

/// Construction path exercised by a setup benchmark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SetupOperation {
    SolverConstruction,
    WorkspaceConstruction,
    WorkspaceReuse,
}

impl SetupOperation {
    /**
     * Parse one stable operation identifier.
     */
    fn parse(value: &str) -> Result<Self, BenchmarkError> {
        match value {
            "solver_construction" => Ok(Self::SolverConstruction),
            "workspace_construction" => Ok(Self::WorkspaceConstruction),
            "workspace_reuse" => Ok(Self::WorkspaceReuse),
            other => Err(BenchmarkError::new(format!(
                "unsupported setup operation {other:?}"
            ))),
        }
    }

    /**
     * Return the stable identifier used by definitions.
     */
    fn identifier(self) -> &'static str {
        match self {
            Self::SolverConstruction => "solver_construction",
            Self::WorkspaceConstruction => "workspace_construction",
            Self::WorkspaceReuse => "workspace_reuse",
        }
    }
}

/// Registered solver and workspace setup workload.
pub struct LeastSquaresSetupWorkload {
    descriptor: WorkloadDescriptor,
}

impl LeastSquaresSetupWorkload {
    /**
     * Create the setup workload descriptor.
     */
    pub fn new() -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                "mathematics.least_squares_setup",
                1,
                "Least-squares setup cost",
                "Measures solver construction, workspace construction or preallocated workspace reuse.",
                BenchmarkCategory::Mathematics,
                vec![
                    ParameterSpec::required("solver", ParameterKind::Text),
                    ParameterSpec::required("rows", ParameterKind::Integer),
                    ParameterSpec::required("columns", ParameterKind::Integer),
                    ParameterSpec::required("operation", ParameterKind::Text),
                    ParameterSpec::optional("tolerance", ParameterKind::Float),
                ],
            ),
        }
    }
}

impl BenchmarkWorkload for LeastSquaresSetupWorkload {
    /**
     * Borrow the immutable workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    /**
     * Resolve the selected solver, dimensions and workspace requirements.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        let solver_choice = SolverChoice::parse(
            parameters
                .text("solver")
                .ok_or_else(|| BenchmarkError::new("missing solver"))?,
        )?;
        let operation = SetupOperation::parse(
            parameters
                .text("operation")
                .ok_or_else(|| BenchmarkError::new("missing operation"))?,
        )?;
        let rows = dimension(parameters, "rows")?;
        let columns = dimension(parameters, "columns")?;
        let tolerance = parameters.float("tolerance");
        if tolerance.is_some_and(|value| !value.is_finite() || value < 0.0) {
            return Err(BenchmarkError::new(
                "tolerance must be finite and nonnegative",
            ));
        }
        let solver = solver_choice.build(tolerance)?;
        let requirements = solver
            .workspace_requirements(rows, columns)
            .map_err(math_error)?;
        let workspace = match operation {
            SetupOperation::WorkspaceReuse => {
                Some(LeastSquaresWorkspace::new(requirements).map_err(math_error)?)
            }
            _ => None,
        };
        Ok(Box::new(PreparedSetup {
            solver_choice,
            operation,
            rows,
            columns,
            tolerance,
            requirements,
            workspace,
        }))
    }
}

/// Prepared setup fixture.
struct PreparedSetup {
    solver_choice: SolverChoice,
    operation: SetupOperation,
    rows: usize,
    columns: usize,
    tolerance: Option<Scalar>,
    requirements: WorkspaceRequirements,
    workspace: Option<LeastSquaresWorkspace>,
}

impl PreparedWorkload for PreparedSetup {
    /**
     * Execute one measured construction or reuse operation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            SetupOperation::SolverConstruction => {
                let solver = self.solver_choice.build(self.tolerance)?;
                black_box(
                    solver
                        .workspace_requirements(self.rows, self.columns)
                        .map_err(math_error)?,
                );
            }
            SetupOperation::WorkspaceConstruction => {
                let workspace =
                    LeastSquaresWorkspace::new(self.requirements).map_err(math_error)?;
                black_box(workspace.requirements());
            }
            SetupOperation::WorkspaceReuse => {
                let workspace = self
                    .workspace
                    .as_mut()
                    .ok_or_else(|| BenchmarkError::new("reuse workspace is missing"))?;
                workspace.reserve(self.requirements).map_err(math_error)?;
                black_box(workspace.requirements());
            }
        }
        Ok(())
    }

    /**
     * Verify that the selected setup path produced compatible storage.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let solver = self.solver_choice.build(self.tolerance)?;
        let requirements = solver
            .workspace_requirements(self.rows, self.columns)
            .map_err(math_error)?;
        if requirements != self.requirements {
            return Err(BenchmarkError::new("workspace requirements changed"));
        }
        if let Some(workspace) = &self.workspace
            && workspace.requirements().scalars() < requirements.scalars()
        {
            return Err(BenchmarkError::new("reuse workspace lost capacity"));
        }
        Ok(())
    }

    /**
     * Report the selected setup path and workspace shape.
     */
    fn details(&self) -> Option<WorkloadDetails> {
        Some(WorkloadDetails {
            note: Some(format!(
                "operation={} solver={} shape={}x{} required_scalars={} required_indices={}",
                self.operation.identifier(),
                self.solver_choice.identifier(),
                self.rows,
                self.columns,
                self.requirements.scalars(),
                self.requirements.indices(),
            )),
            ..WorkloadDetails::default()
        })
    }
}

/**
 * Read one positive matrix dimension.
 */
fn dimension(parameters: &BenchmarkParameters, name: &str) -> Result<usize, BenchmarkError> {
    let value = parameters
        .integer(name)
        .ok_or_else(|| BenchmarkError::new(format!("missing {name}")))?;
    usize::try_from(value)
        .ok()
        .filter(|value| *value > 0 && *value <= 4_096)
        .ok_or_else(|| BenchmarkError::new(format!("{name} must be between 1 and 4096")))
}

/**
 * Convert one mathematical error into the benchmark error surface.
 */
fn math_error(error: boundless_math::MathError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register least-squares setup workloads.
 */
pub fn register(registry: &mut BenchmarkRegistry) -> Result<(), crate::registry::RegistryError> {
    registry.register(LeastSquaresSetupWorkload::new())
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Build deterministic workload settings for module tests.
     */
    fn settings() -> WorkloadSettings {
        WorkloadSettings {
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 250_000,
            warmup_operations: 0,
            iterations: 3,
            repetitions: 1,
            batch_size: 1,
            seed: 1,
            max_workload_duration_ns: 60_000_000_000,
        }
    }

    /**
     * Build parameters for one setup instance.
     */
    fn parameters(operation: &str) -> BenchmarkParameters {
        BenchmarkParameters::new()
            .with("solver", "svd")
            .with("rows", 12_i64)
            .with("columns", 6_i64)
            .with("operation", operation)
    }

    /**
     * Verify every setup operation.
     */
    #[test]
    fn setup_paths_execute_and_verify() {
        let workload = LeastSquaresSetupWorkload::new();
        for operation in [
            "solver_construction",
            "workspace_construction",
            "workspace_reuse",
        ] {
            let mut prepared = workload
                .prepare(&parameters(operation), &settings())
                .expect("prepare");
            for _ in 0..3 {
                prepared.operation().expect("operation");
            }
            prepared.verify().expect("verify");
            assert!(prepared.details().is_some());
        }
    }

    /**
     * Verify invalid selector rejection.
     */
    #[test]
    fn invalid_selectors_are_rejected() {
        let workload = LeastSquaresSetupWorkload::new();
        assert!(
            workload
                .prepare(&parameters("unknown"), &settings())
                .is_err()
        );
        let mut parameters = parameters("workspace_construction");
        parameters.insert("solver", "unknown");
        assert!(workload.prepare(&parameters, &settings()).is_err());
    }
}
