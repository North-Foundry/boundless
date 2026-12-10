//! Prepared inverse-kinematics benchmark workloads.

use std::sync::Arc;

use boundless_kinematics::Scalar;
use boundless_kinematics::compiler::CompiledKinematics;
use boundless_kinematics::runtime::KinematicConfiguration;
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolutionStatus,
    SolverWorkspace,
};
use boundless_kinematics::tasks::KinematicTask;

use super::kinematics_trajectory::{ModelChoice, PathChoice, build_trajectory};
use super::solver_choice::SolverChoice;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkRegistry, BenchmarkWorkload,
    ParameterKind, ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadDetails,
    WorkloadSettings,
};

/// Setup path exercised by the prepared inverse setup workload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SetupOperation {
    Combined,
    WorkspaceConstruction,
    WorkspacePrepare,
    SolutionPrepare,
}

impl SetupOperation {
    /**
     * Parse one stable setup operation identifier.
     */
    fn parse(value: &str) -> Result<Self, BenchmarkError> {
        match value {
            "combined" => Ok(Self::Combined),
            "workspace_construction" => Ok(Self::WorkspaceConstruction),
            "workspace_prepare" => Ok(Self::WorkspacePrepare),
            "solution_prepare" => Ok(Self::SolutionPrepare),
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
            Self::Combined => "combined",
            Self::WorkspaceConstruction => "workspace_construction",
            Self::WorkspacePrepare => "workspace_prepare",
            Self::SolutionPrepare => "solution_prepare",
        }
    }
}

/// Prepared inverse path exercised by the prepared inverse workload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PreparedOperation {
    Solve,
    TargetUpdate,
    SeedUpdate,
}

impl PreparedOperation {
    /**
     * Parse one stable prepared operation identifier.
     */
    fn parse(value: &str) -> Result<Self, BenchmarkError> {
        match value {
            "solve" => Ok(Self::Solve),
            "target_update" => Ok(Self::TargetUpdate),
            "seed_update" => Ok(Self::SeedUpdate),
            other => Err(BenchmarkError::new(format!(
                "unsupported prepared operation {other:?}"
            ))),
        }
    }

    /**
     * Return the stable identifier used by definitions.
     */
    fn identifier(self) -> &'static str {
        match self {
            Self::Solve => "solve",
            Self::TargetUpdate => "target_update",
            Self::SeedUpdate => "seed_update",
        }
    }
}

/// Registered prepared inverse-kinematics workload.
pub struct PreparedInverseWorkload {
    descriptor: WorkloadDescriptor,
}

/// Registered prepared inverse setup workload.
pub struct PreparedInverseSetupWorkload {
    descriptor: WorkloadDescriptor,
}

impl PreparedInverseSetupWorkload {
    /**
     * Create the prepared inverse setup workload descriptor.
     */
    pub fn new() -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                "kinematics.prepared_inverse_setup",
                1,
                "Prepared inverse kinematics setup",
                "Measures kinematic workspace, mathematical workspace and output preparation without a solve.",
                BenchmarkCategory::Kinematics,
                vec![
                    ParameterSpec::optional("model", ParameterKind::Text),
                    ParameterSpec::optional("solver", ParameterKind::Text),
                    ParameterSpec::optional("path", ParameterKind::Text),
                    ParameterSpec::required("targets", ParameterKind::Integer),
                    ParameterSpec::optional("tolerance", ParameterKind::Float),
                    ParameterSpec::optional("operation", ParameterKind::Text),
                ],
            ),
        }
    }
}

impl PreparedInverseWorkload {
    /**
     * Create the prepared inverse-kinematics workload descriptor.
     */
    pub fn new() -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                "kinematics.prepared_inverse",
                1,
                "Prepared inverse kinematics",
                "Measures repeated prepared inverse solves with reused workspace, output storage and compatible target and seed updates.",
                BenchmarkCategory::Kinematics,
                vec![
                    ParameterSpec::optional("model", ParameterKind::Text),
                    ParameterSpec::optional("solver", ParameterKind::Text),
                    ParameterSpec::optional("path", ParameterKind::Text),
                    ParameterSpec::required("targets", ParameterKind::Integer),
                    ParameterSpec::optional("tolerance", ParameterKind::Float),
                    ParameterSpec::optional("operation", ParameterKind::Text),
                ],
            ),
        }
    }
}

impl BenchmarkWorkload for PreparedInverseWorkload {
    /**
     * Borrow the immutable workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    /**
     * Prepare the model, target sequence, solver storage and output buffers.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        let model = ModelChoice::parse(parameters.text("model").unwrap_or("bed_slinger"))?;
        let path = PathChoice::parse(parameters.text("path").unwrap_or("straight"))?;
        let solver_choice = SolverChoice::parse(
            parameters
                .text("solver")
                .unwrap_or("normal_equations_cholesky"),
        )?;
        let targets = parameters
            .integer("targets")
            .and_then(|value| usize::try_from(value).ok())
            .filter(|targets| (2..=4_096).contains(targets))
            .ok_or_else(|| BenchmarkError::new("targets must be between 2 and 4096"))?;
        let tolerance = parameters.float("tolerance");
        if tolerance.is_some_and(|value| !value.is_finite() || value < 0.0) {
            return Err(BenchmarkError::new(
                "tolerance must be finite and nonnegative",
            ));
        }
        let operation = PreparedOperation::parse(parameters.text("operation").unwrap_or("solve"))?;
        let (compiled, tasks, _expected_step) = build_trajectory(model, path, targets)?;
        if tasks.len() < 2 {
            return Err(BenchmarkError::new(
                "a prepared inverse fixture requires at least two targets",
            ));
        }
        let neutral = compiled.neutral_configuration().map_err(kinematics_error)?;
        let mut alternate_coordinates = neutral.coordinates().to_vec();
        for (index, coordinate) in alternate_coordinates.iter_mut().enumerate() {
            *coordinate += 0.01 * (index as Scalar + 1.0);
        }
        let alternate_seed =
            KinematicConfiguration::from_coordinates(&compiled, alternate_coordinates)
                .map_err(kinematics_error)?;
        let problem =
            KinematicProblem::new_shared(compiled.clone(), Arc::clone(&tasks[0]), neutral.clone())
                .map_err(kinematics_error)?;
        let mut workspace = SolverWorkspace::new(compiled).map_err(kinematics_error)?;
        let mut solution = KinematicSolution::invalid();
        let solver = solver_choice.build(tolerance)?;
        DampedLeastSquares::from_linear_solver(solver.as_ref())
            .prepare(&problem, &mut workspace, &mut solution)
            .map_err(kinematics_error)?;
        Ok(Box::new(PreparedInverse {
            solver,
            problem,
            tasks,
            workspace,
            solution,
            seed: neutral,
            alternate_seed,
            index: 0,
            solved: 0,
            failed: 0,
            target_updates: 0,
            seed_updates: 0,
            iterations_total: 0,
            maximum_iterations: 0,
            maximum_residual: 0.0,
            model,
            path,
            solver_choice,
            operation,
        }))
    }
}

impl BenchmarkWorkload for PreparedInverseSetupWorkload {
    /**
     * Borrow the immutable workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    /**
     * Construct the compiled model, task handles and mathematical solver once.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        let model = ModelChoice::parse(parameters.text("model").unwrap_or("bed_slinger"))?;
        let path = PathChoice::parse(parameters.text("path").unwrap_or("straight"))?;
        let solver_choice = SolverChoice::parse(
            parameters
                .text("solver")
                .unwrap_or("normal_equations_cholesky"),
        )?;
        let targets = parameters
            .integer("targets")
            .and_then(|value| usize::try_from(value).ok())
            .filter(|targets| (2..=4_096).contains(targets))
            .ok_or_else(|| BenchmarkError::new("targets must be between 2 and 4096"))?;
        let tolerance = parameters.float("tolerance");
        if tolerance.is_some_and(|value| !value.is_finite() || value < 0.0) {
            return Err(BenchmarkError::new(
                "tolerance must be finite and nonnegative",
            ));
        }
        let operation = SetupOperation::parse(parameters.text("operation").unwrap_or("combined"))?;
        let (compiled, tasks, _expected_step) = build_trajectory(model, path, targets)?;
        let neutral = compiled.neutral_configuration().map_err(kinematics_error)?;
        let problem =
            KinematicProblem::new_shared(compiled.clone(), Arc::clone(&tasks[0]), neutral)
                .map_err(kinematics_error)?;
        Ok(Box::new(PreparedInverseSetup {
            solver: solver_choice.build(tolerance)?,
            compiled,
            problem,
            model,
            path,
            solver_choice,
            operation,
        }))
    }
}

/// Prepared inverse setup fixture.
struct PreparedInverseSetup {
    solver: Box<dyn boundless_kinematics::solvers::LeastSquaresSolver>,
    compiled: CompiledKinematics,
    problem: KinematicProblem,
    model: ModelChoice,
    path: PathChoice,
    solver_choice: SolverChoice,
    operation: SetupOperation,
}

impl PreparedWorkload for PreparedInverseSetup {
    /**
     * Execute one fresh workspace and output preparation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            SetupOperation::Combined => {
                let mut workspace =
                    SolverWorkspace::new(self.compiled.clone()).map_err(kinematics_error)?;
                let mut output = KinematicSolution::invalid();
                DampedLeastSquares::from_linear_solver(self.solver.as_ref())
                    .prepare(&self.problem, &mut workspace, &mut output)
                    .map_err(kinematics_error)?;
                std::hint::black_box(workspace.is_prepared());
            }
            SetupOperation::WorkspaceConstruction => {
                let workspace =
                    SolverWorkspace::new(self.compiled.clone()).map_err(kinematics_error)?;
                std::hint::black_box(workspace.is_prepared());
            }
            SetupOperation::WorkspacePrepare => {
                let mut workspace =
                    SolverWorkspace::new(self.compiled.clone()).map_err(kinematics_error)?;
                workspace.prepare(&self.problem).map_err(kinematics_error)?;
                std::hint::black_box(workspace.is_prepared());
            }
            SetupOperation::SolutionPrepare => {
                let mut output = KinematicSolution::invalid();
                output.prepare(&self.problem).map_err(kinematics_error)?;
                std::hint::black_box(output.is_prepared_for(&self.problem));
            }
        }
        Ok(())
    }

    /**
     * Verify the prepared workspace reports a complete preparation.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        match self.operation {
            SetupOperation::Combined | SetupOperation::WorkspacePrepare => {
                let mut workspace =
                    SolverWorkspace::new(self.compiled.clone()).map_err(kinematics_error)?;
                workspace.prepare(&self.problem).map_err(kinematics_error)?;
                if !workspace.is_prepared() {
                    return Err(BenchmarkError::new("workspace did not report preparation"));
                }
            }
            SetupOperation::WorkspaceConstruction => {
                let workspace =
                    SolverWorkspace::new(self.compiled.clone()).map_err(kinematics_error)?;
                if workspace.is_prepared() {
                    return Err(BenchmarkError::new(
                        "fresh workspace unexpectedly reported preparation",
                    ));
                }
            }
            SetupOperation::SolutionPrepare => {
                let mut output = KinematicSolution::invalid();
                output.prepare(&self.problem).map_err(kinematics_error)?;
                if !output.is_prepared_for(&self.problem) {
                    return Err(BenchmarkError::new(
                        "solution output did not report prepared storage",
                    ));
                }
            }
        }
        Ok(())
    }

    /**
     * Report the selected model and solver.
     */
    fn details(&self) -> Option<WorkloadDetails> {
        Some(WorkloadDetails {
            note: Some(format!(
                "operation={} model={} path={} solver={}",
                self.operation.identifier(),
                self.model.identifier(),
                self.path.identifier(),
                self.solver_choice.identifier(),
            )),
            successful_solves: Some(0),
            failed_solves: Some(0),
            ..WorkloadDetails::default()
        })
    }
}

/// Prepared inverse fixture with recycled targets and warm-start seeds.
struct PreparedInverse {
    solver: Box<dyn boundless_kinematics::solvers::LeastSquaresSolver>,
    problem: KinematicProblem,
    tasks: Vec<Arc<dyn KinematicTask>>,
    workspace: SolverWorkspace,
    solution: KinematicSolution,
    seed: KinematicConfiguration,
    alternate_seed: KinematicConfiguration,
    index: usize,
    solved: u64,
    failed: u64,
    target_updates: u64,
    seed_updates: u64,
    iterations_total: u64,
    maximum_iterations: u64,
    maximum_residual: Scalar,
    model: ModelChoice,
    path: PathChoice,
    solver_choice: SolverChoice,
    operation: PreparedOperation,
}

impl PreparedWorkload for PreparedInverse {
    /**
     * Execute one prepared solve with a compatible target and seed update.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            PreparedOperation::TargetUpdate => {
                let task = self
                    .tasks
                    .get(self.index)
                    .ok_or_else(|| BenchmarkError::new("trajectory exhausted"))?;
                self.problem
                    .set_task_shared(Arc::clone(task))
                    .map_err(kinematics_error)?;
                self.index = (self.index + 1) % self.tasks.len();
                self.target_updates += 1;
                return Ok(());
            }
            PreparedOperation::SeedUpdate => {
                self.problem
                    .set_seed(&self.alternate_seed)
                    .map_err(kinematics_error)?;
                self.seed_updates += 1;
                return Ok(());
            }
            PreparedOperation::Solve => {}
        }
        self.problem
            .set_seed(&self.seed)
            .map_err(kinematics_error)?;
        self.problem
            .set_task_shared(Arc::clone(&self.tasks[self.index]))
            .map_err(kinematics_error)?;
        let outcome = DampedLeastSquares::from_linear_solver(self.solver.as_ref()).solve_into(
            &self.problem,
            &mut self.workspace,
            &mut self.solution,
        );
        match outcome {
            Ok(()) if self.solution.status() == SolutionStatus::Converged => {
                let configuration = self.solution.configuration().ok_or_else(|| {
                    BenchmarkError::new("converged solve returned no configuration")
                })?;
                self.seed.clone_from(configuration);
                self.maximum_residual = self
                    .maximum_residual
                    .max(self.solution.final_residual_norm());
                self.iterations_total = self
                    .iterations_total
                    .saturating_add(self.solution.iterations() as u64);
                self.maximum_iterations = self
                    .maximum_iterations
                    .max(self.solution.iterations() as u64);
                self.solved += 1;
                self.index = (self.index + 1) % self.tasks.len();
                Ok(())
            }
            Ok(()) => {
                self.failed += 1;
                Err(BenchmarkError::new(format!(
                    "prepared target failed with status {:?}",
                    self.solution.status()
                )))
            }
            Err(error) => {
                self.failed += 1;
                Err(kinematics_error(error))
            }
        }
    }

    /**
     * Require every executed target to converge with a small residual.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.failed > 0 {
            return Err(BenchmarkError::new(format!(
                "{} prepared operations failed",
                self.failed
            )));
        }
        match self.operation {
            PreparedOperation::TargetUpdate => {
                if self.target_updates == 0 {
                    return Err(BenchmarkError::new("no target update was executed"));
                }
                return Ok(());
            }
            PreparedOperation::SeedUpdate => {
                if self.seed_updates == 0 {
                    return Err(BenchmarkError::new("no seed update was executed"));
                }
                return Ok(());
            }
            PreparedOperation::Solve => {}
        }
        if self.solved == 0 {
            return Err(BenchmarkError::new("no prepared target was solved"));
        }
        if self.maximum_residual > 1e-5 {
            return Err(BenchmarkError::new(format!(
                "maximum prepared residual {} exceeds the benchmark tolerance",
                self.maximum_residual
            )));
        }
        Ok(())
    }

    /**
     * Report prepared-solve counts, iterations and diagnostics.
     */
    fn details(&self) -> Option<WorkloadDetails> {
        let diagnostics = self.solution.diagnostics();
        Some(WorkloadDetails {
            note: Some(format!(
                "operation={} model={} path={} solver={} targets={} solved={} failed={} target_updates={} seed_updates={} iterations_total={} mean_iterations={:.3} max_iterations={} max_residual={:.6e} backtracking_steps={} candidate_evaluations={}",
                self.operation.identifier(),
                self.model.identifier(),
                self.path.identifier(),
                self.solver_choice.identifier(),
                self.tasks.len(),
                self.solved,
                self.failed,
                self.target_updates,
                self.seed_updates,
                self.iterations_total,
                self.iterations_total as f64 / self.solved.max(1) as f64,
                self.maximum_iterations,
                self.maximum_residual,
                diagnostics.backtracking_steps,
                diagnostics.candidate_evaluations,
            )),
            residual_norm: Some(self.maximum_residual),
            successful_solves: Some(self.solved),
            failed_solves: Some(self.failed),
            iterations: Some(self.maximum_iterations),
            estimated_rank: diagnostics
                .augmented_system
                .and_then(|diagnostics| diagnostics.estimated_rank)
                .map(|rank| rank as u64),
            condition_number: diagnostics
                .augmented_system
                .and_then(|diagnostics| diagnostics.condition_number),
            ..WorkloadDetails::default()
        })
    }
}

/**
 * Convert one kinematic error into the benchmark error surface.
 */
fn kinematics_error(error: boundless_kinematics::KinematicsError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register prepared inverse-kinematics workloads.
 */
pub fn register(registry: &mut BenchmarkRegistry) -> Result<(), crate::registry::RegistryError> {
    registry.register(PreparedInverseWorkload::new())?;
    registry.register(PreparedInverseSetupWorkload::new())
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
            iterations: 6,
            repetitions: 1,
            batch_size: 1,
            seed: 5,
            max_workload_duration_ns: 60_000_000_000,
        }
    }

    /**
     * Build parameters for one prepared fixture.
     */
    fn parameters(model: &str, solver: &str, path: &str) -> BenchmarkParameters {
        BenchmarkParameters::new()
            .with("model", model)
            .with("solver", solver)
            .with("path", path)
            .with("targets", 6_i64)
    }

    /**
     * Execute and verify one prepared fixture.
     */
    fn run(parameters: &BenchmarkParameters) {
        let workload = PreparedInverseWorkload::new();
        let settings = settings();
        let mut prepared = workload.prepare(parameters, &settings).expect("prepare");
        for _ in 0..settings.iterations {
            prepared.operation().expect("operation");
        }
        prepared.verify().expect("verify");
        assert!(prepared.details().is_some());
    }

    /**
     * Verify every reference model and mathematical solver.
     */
    #[test]
    fn prepared_inverse_converges_for_every_model_and_solver() {
        for model in ["bed_slinger", "cartesian_xyzc_head", "cartesian_xyzc_table"] {
            for solver in ["normal_equations_cholesky", "householder_qr", "svd"] {
                run(&parameters(model, solver, "circle"));
            }
        }
        run(&parameters(
            "synthetic_serial_6",
            "normal_equations_cholesky",
            "coordinated",
        ));
        for solver in ["normal_equations_cholesky", "householder_qr", "svd"] {
            run(&parameters("synthetic_redundant", solver, "circle"));
        }
    }

    /**
     * Verify invalid selector rejection.
     */
    #[test]
    fn invalid_selectors_are_rejected() {
        let workload = PreparedInverseWorkload::new();
        let settings = settings();
        assert!(
            workload
                .prepare(&parameters("unknown", "svd", "straight"), &settings)
                .is_err()
        );
        assert!(
            workload
                .prepare(&parameters("bed_slinger", "unknown", "straight"), &settings)
                .is_err()
        );
        assert!(
            workload
                .prepare(&parameters("bed_slinger", "svd", "unknown"), &settings)
                .is_err()
        );
    }

    /**
     * Verify the setup workload prepares fresh storage for every model.
     */
    #[test]
    fn prepared_setup_executes_for_every_model() {
        let workload = PreparedInverseSetupWorkload::new();
        let settings = settings();
        for model in ["bed_slinger", "cartesian_xyzc_head", "synthetic_redundant"] {
            let mut prepared = workload
                .prepare(&parameters(model, "svd", "straight"), &settings)
                .expect("prepare");
            prepared.operation().expect("operation");
            prepared.verify().expect("verify");
            assert!(prepared.details().is_some());
        }
    }

    /**
     * Verify every isolated setup path and prepared update path.
     */
    #[test]
    fn setup_and_update_operations_execute() {
        let workload = PreparedInverseSetupWorkload::new();
        let settings = settings();
        for operation in [
            "workspace_construction",
            "workspace_prepare",
            "solution_prepare",
            "combined",
        ] {
            let mut parameters = parameters("bed_slinger", "svd", "straight");
            parameters.insert("operation", operation);
            let mut prepared = workload
                .prepare(&parameters, &settings)
                .expect("setup prepare");
            prepared.operation().expect("setup operation");
            prepared.verify().expect("setup verify");
        }
        let workload = PreparedInverseWorkload::new();
        for operation in ["target_update", "seed_update"] {
            let mut parameters = parameters("bed_slinger", "svd", "straight");
            parameters.insert("operation", operation);
            let mut prepared = workload
                .prepare(&parameters, &settings)
                .expect("update prepare");
            for _ in 0..3 {
                prepared.operation().expect("update operation");
            }
            prepared.verify().expect("update verify");
        }
    }
}
