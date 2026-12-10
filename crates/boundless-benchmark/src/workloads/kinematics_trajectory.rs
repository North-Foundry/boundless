//! Continuous trajectory inverse-kinematics benchmark workloads.

use std::sync::Arc;

use boundless_kinematics::compiler::CompiledKinematics;
use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::identity::FrameId;
use boundless_kinematics::joints::RevoluteJoint;
use boundless_kinematics::models::{BedSlinger, CartesianXYZCHead, CartesianXYZCTable};
use boundless_kinematics::runtime::KinematicConfiguration;
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolutionStatus,
    SolverWorkspace,
};
use boundless_kinematics::tasks::{KinematicTask, PositionTask};
use boundless_kinematics::{Scalar, Transform3, Vector3};

use super::kinematics_inverse::XYZCModel;
use super::solver_choice::SolverChoice;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkRegistry, BenchmarkWorkload,
    ParameterKind, ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadDetails,
    WorkloadSettings,
};

/// Compiled model, ordered target tasks and the expected per-target scalar step.
pub(crate) type TrajectoryFixture = (CompiledKinematics, Vec<Arc<dyn KinematicTask>>, Scalar);

/// Reference mechanism exercised by a continuous-trajectory benchmark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ModelChoice {
    BedSlinger,
    CartesianXYZCHead,
    CartesianXYZCTable,
    SyntheticSerial6,
    SyntheticRedundant,
}

impl ModelChoice {
    /**
     * Parse one stable model identifier.
     */
    pub(crate) fn parse(value: &str) -> Result<Self, BenchmarkError> {
        match value {
            "bed_slinger" => Ok(Self::BedSlinger),
            "cartesian_xyzc_head" => Ok(Self::CartesianXYZCHead),
            "cartesian_xyzc_table" => Ok(Self::CartesianXYZCTable),
            "synthetic_serial_6" => Ok(Self::SyntheticSerial6),
            "synthetic_redundant" => Ok(Self::SyntheticRedundant),
            other => Err(BenchmarkError::new(format!(
                "unsupported trajectory model {other:?}"
            ))),
        }
    }

    /**
     * Return the stable identifier used by definitions.
     */
    pub(crate) fn identifier(self) -> &'static str {
        match self {
            Self::BedSlinger => "bed_slinger",
            Self::CartesianXYZCHead => "cartesian_xyzc_head",
            Self::CartesianXYZCTable => "cartesian_xyzc_table",
            Self::SyntheticSerial6 => "synthetic_serial_6",
            Self::SyntheticRedundant => "synthetic_redundant",
        }
    }
}

/// Path shape exercised by a continuous trajectory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PathChoice {
    Straight,
    Circle,
    Coordinated,
}

impl PathChoice {
    /**
     * Parse one stable path identifier.
     */
    pub(crate) fn parse(value: &str) -> Result<Self, BenchmarkError> {
        match value {
            "straight" => Ok(Self::Straight),
            "circle" => Ok(Self::Circle),
            "coordinated" => Ok(Self::Coordinated),
            other => Err(BenchmarkError::new(format!(
                "unsupported trajectory path {other:?}"
            ))),
        }
    }

    /**
     * Return the stable identifier used by definitions.
     */
    pub(crate) fn identifier(self) -> &'static str {
        match self {
            Self::Straight => "straight",
            Self::Circle => "circle",
            Self::Coordinated => "coordinated",
        }
    }
}

/// Registered continuous trajectory workload.
pub struct TrajectoryWorkload {
    descriptor: WorkloadDescriptor,
}

impl TrajectoryWorkload {
    /**
     * Create the continuous trajectory workload descriptor.
     */
    pub fn new() -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                "kinematics.trajectory",
                1,
                "Continuous trajectory inverse kinematics",
                "Measures sequential inverse solves along a deterministic path, seeding each target with the previous solution. Warm-up must remain zero because the fixture is a finite trajectory.",
                BenchmarkCategory::Kinematics,
                vec![
                    ParameterSpec::optional("model", ParameterKind::Text),
                    ParameterSpec::optional("solver", ParameterKind::Text),
                    ParameterSpec::optional("path", ParameterKind::Text),
                    ParameterSpec::optional("targets", ParameterKind::Integer),
                    ParameterSpec::optional("tolerance", ParameterKind::Float),
                ],
            ),
        }
    }
}

impl BenchmarkWorkload for TrajectoryWorkload {
    /**
     * Borrow the immutable workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    /**
     * Build the target sequence and solve its first target outside timing.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        if settings.warmup_operations > 0 {
            return Err(BenchmarkError::new(
                "continuous trajectory workloads require zero warm-up operations",
            ));
        }
        let model = ModelChoice::parse(parameters.text("model").unwrap_or("bed_slinger"))?;
        let path = PathChoice::parse(parameters.text("path").unwrap_or("circle"))?;
        let targets = parameters.integer("targets").unwrap_or(128);
        let targets = usize::try_from(targets)
            .ok()
            .filter(|targets| (2..=4_096).contains(targets))
            .ok_or_else(|| BenchmarkError::new("targets must be between 2 and 4096"))?;
        let solver_choice = SolverChoice::parse(
            parameters
                .text("solver")
                .unwrap_or("normal_equations_cholesky"),
        )?;
        let tolerance = parameters.float("tolerance");
        if tolerance.is_some_and(|value| !value.is_finite() || value < 0.0) {
            return Err(BenchmarkError::new(
                "tolerance must be finite and nonnegative",
            ));
        }
        let (compiled, tasks, expected_max_step) = build_trajectory(model, path, targets)?;
        if tasks.len() < 2 {
            return Err(BenchmarkError::new(
                "a trajectory requires at least two targets",
            ));
        }
        let initial = compiled.neutral_configuration().map_err(kinematics_error)?;
        let problem =
            KinematicProblem::new_shared(compiled.clone(), Arc::clone(&tasks[0]), initial.clone())
                .map_err(kinematics_error)?;
        let solver = solver_choice.build(tolerance)?;
        let mut workspace = SolverWorkspace::new(compiled).map_err(kinematics_error)?;
        let mut solution = KinematicSolution::invalid();
        DampedLeastSquares::from_linear_solver(solver.as_ref())
            .prepare(&problem, &mut workspace, &mut solution)
            .map_err(kinematics_error)?;
        DampedLeastSquares::from_linear_solver(solver.as_ref())
            .solve_into(&problem, &mut workspace, &mut solution)
            .map_err(kinematics_error)?;
        if solution.status() != SolutionStatus::Converged {
            return Err(BenchmarkError::new(
                "initial trajectory target did not converge during preparation",
            ));
        }
        let mut seed = initial;
        seed.clone_from(solution.configuration().ok_or_else(|| {
            BenchmarkError::new("initial trajectory target returned no configuration")
        })?);
        Ok(Box::new(PreparedTrajectory {
            solver,
            problem,
            tasks,
            workspace,
            solution,
            seed,
            index: 1,
            solved: 0,
            failed: 0,
            iterations_total: 0,
            max_residual: 0.0,
            max_continuity: 0.0,
            expected_max_step,
            model,
            path,
            solver_choice,
        }))
    }
}

/// Prepared continuous trajectory fixture.
struct PreparedTrajectory {
    solver: Box<dyn boundless_kinematics::solvers::LeastSquaresSolver>,
    problem: KinematicProblem,
    tasks: Vec<Arc<dyn KinematicTask>>,
    workspace: SolverWorkspace,
    solution: KinematicSolution,
    seed: KinematicConfiguration,
    index: usize,
    solved: u64,
    failed: u64,
    iterations_total: u64,
    max_residual: Scalar,
    max_continuity: Scalar,
    expected_max_step: Scalar,
    model: ModelChoice,
    path: PathChoice,
    solver_choice: SolverChoice,
}

impl PreparedWorkload for PreparedTrajectory {
    /**
     * Solve the next target using the previous solution as the seed.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let task = self
            .tasks
            .get(self.index)
            .ok_or_else(|| BenchmarkError::new("trajectory exhausted"))?;
        self.problem
            .set_task_shared(Arc::clone(task))
            .map_err(kinematics_error)?;
        self.problem
            .set_seed(&self.seed)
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
                let continuity = configuration_distance(&self.seed, configuration)?;
                self.seed.clone_from(configuration);
                self.max_continuity = self.max_continuity.max(continuity);
                self.max_residual = self.max_residual.max(self.solution.final_residual_norm());
                self.iterations_total = self
                    .iterations_total
                    .saturating_add(self.solution.iterations() as u64);
                self.solved += 1;
                self.index += 1;
                Ok(())
            }
            Ok(()) => {
                self.failed += 1;
                Err(BenchmarkError::new(format!(
                    "trajectory target failed with status {:?}",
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
     * Verify all executed targets converged with a small residual and smooth
     * configuration continuity.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.solved == 0 {
            return Err(BenchmarkError::new("no trajectory target was solved"));
        }
        if self.failed > 0 {
            return Err(BenchmarkError::new(format!(
                "{} trajectory targets failed",
                self.failed
            )));
        }
        let required = (self.tasks.len() - 1) as u64;
        if self.solved != required {
            return Err(BenchmarkError::new(format!(
                "trajectory executed {} of {required} required targets",
                self.solved
            )));
        }
        if self.max_residual > 1e-5 {
            return Err(BenchmarkError::new(format!(
                "maximum trajectory residual {} exceeds the benchmark tolerance",
                self.max_residual
            )));
        }
        if self.max_continuity > self.expected_max_step * 3.0 + 0.5 {
            return Err(BenchmarkError::new(format!(
                "maximum configuration continuity jump {} exceeds the benchmark tolerance",
                self.max_continuity
            )));
        }
        Ok(())
    }

    /**
     * Report per-trajectory counts and continuity diagnostics.
     */
    fn details(&self) -> Option<WorkloadDetails> {
        Some(WorkloadDetails {
            note: Some(format!(
                "model={} path={} solver={} targets={} solved={} failed={} iterations_total={} mean_iterations={:.3} max_residual={:.6e} max_continuity={:.6e}",
                self.model.identifier(),
                self.path.identifier(),
                self.solver_choice.identifier(),
                self.tasks.len(),
                self.solved,
                self.failed,
                self.iterations_total,
                self.iterations_total as f64 / self.solved.max(1) as f64,
                self.max_residual,
                self.max_continuity,
            )),
            residual_norm: Some(self.max_residual),
            successful_solves: Some(self.solved),
            failed_solves: Some(self.failed),
            iterations: Some(self.iterations_total / self.solved.max(1)),
            max_continuity: Some(self.max_continuity),
            expected_max_continuity: Some(self.expected_max_step),
            ..WorkloadDetails::default()
        })
    }

    /**
     * Stop after one pass so the next repetition starts from a fresh fixture.
     */
    fn operation_limit(&self) -> Option<u64> {
        Some((self.tasks.len() - 1) as u64)
    }
}

/**
 * Build the model-specific target sequence.
 */
pub(crate) fn build_trajectory(
    model: ModelChoice,
    path: PathChoice,
    targets: usize,
) -> Result<TrajectoryFixture, BenchmarkError> {
    match model {
        ModelChoice::BedSlinger => bed_slinger_trajectory(path, targets),
        ModelChoice::CartesianXYZCHead | ModelChoice::CartesianXYZCTable => {
            xyzc_trajectory(model, path, targets)
        }
        ModelChoice::SyntheticSerial6 => synthetic_trajectory(targets),
        ModelChoice::SyntheticRedundant => synthetic_redundant_trajectory(targets),
    }
}

/**
 * Build a bed-slinger straight or circular position trajectory.
 */
fn bed_slinger_trajectory(
    path: PathChoice,
    targets: usize,
) -> Result<TrajectoryFixture, BenchmarkError> {
    let model = BedSlinger::builder().build().map_err(kinematics_error)?;
    let compiled = model.compile().map_err(kinematics_error)?;
    let mut tasks = Vec::with_capacity(targets);
    let mut previous_reference = None;
    let mut expected_max_step: Scalar = 0.0;
    for index in 0..targets {
        let progress = index as Scalar / (targets - 1) as Scalar;
        let (x, y, z) = match path {
            PathChoice::Straight => (
                10.0 + 60.0 * progress,
                -30.0 + 60.0 * progress,
                10.0 + 10.0 * progress,
            ),
            PathChoice::Circle | PathChoice::Coordinated => {
                let angle = std::f64::consts::TAU * progress;
                (
                    40.0 + 20.0 * angle.cos(),
                    -20.0 + 20.0 * angle.sin(),
                    15.0 + 3.0 * (2.0 * angle).sin(),
                )
            }
        };
        let mut reference = compiled.neutral_configuration().map_err(kinematics_error)?;
        reference
            .set_joint(model.joints().x, &[x])
            .map_err(kinematics_error)?;
        reference
            .set_joint(model.joints().y, &[y])
            .map_err(kinematics_error)?;
        reference
            .set_joint(model.joints().z, &[z])
            .map_err(kinematics_error)?;
        update_expected_step(&mut expected_max_step, &mut previous_reference, &reference);
        let target = relative_position(
            &compiled,
            &reference,
            model.frames().build_plate,
            model.frames().nozzle_tcp,
        )?;
        tasks.push(Arc::new(model.position_task(target)) as Arc<dyn KinematicTask>);
    }
    Ok((compiled, tasks, expected_max_step))
}

/**
 * Build a Cartesian XYZC straight, circular or coordinated trajectory.
 */
fn xyzc_trajectory(
    model_choice: ModelChoice,
    path: PathChoice,
    targets: usize,
) -> Result<TrajectoryFixture, BenchmarkError> {
    match model_choice {
        ModelChoice::CartesianXYZCHead => xyzc_tasks(
            CartesianXYZCHead::builder()
                .build()
                .map_err(kinematics_error)?,
            path,
            targets,
        ),
        ModelChoice::CartesianXYZCTable => xyzc_tasks(
            CartesianXYZCTable::builder()
                .build()
                .map_err(kinematics_error)?,
            path,
            targets,
        ),
        _ => Err(BenchmarkError::new("not an XYZC model")),
    }
}

/**
 * Build XYZC tasks for one concrete reference topology.
 */
fn xyzc_tasks<M: XYZCModel>(
    model: M,
    path: PathChoice,
    targets: usize,
) -> Result<TrajectoryFixture, BenchmarkError> {
    let compiled = model.compile().map_err(kinematics_error)?;
    let mut tasks = Vec::with_capacity(targets);
    let mut previous_reference = None;
    let mut expected_max_step: Scalar = 0.0;
    for index in 0..targets {
        let progress = index as Scalar / (targets - 1) as Scalar;
        let (x, y, z, c) = match path {
            PathChoice::Straight => (
                20.0 + 80.0 * progress,
                10.0 + 60.0 * progress,
                10.0 + 30.0 * progress,
                0.6 * progress,
            ),
            PathChoice::Circle | PathChoice::Coordinated => {
                let angle = std::f64::consts::TAU * progress;
                (
                    70.0 + 20.0 * angle.cos(),
                    40.0 + 20.0 * angle.sin(),
                    25.0 + 5.0 * (2.0 * angle).sin(),
                    angle,
                )
            }
        };
        let mut reference = compiled.neutral_configuration().map_err(kinematics_error)?;
        let joints = model.joints();
        reference
            .set_joint(joints.x, &[x])
            .map_err(kinematics_error)?;
        reference
            .set_joint(joints.y, &[y])
            .map_err(kinematics_error)?;
        reference
            .set_joint(joints.z, &[z])
            .map_err(kinematics_error)?;
        reference
            .set_joint(joints.c, &[c])
            .map_err(kinematics_error)?;
        update_expected_step(&mut expected_max_step, &mut previous_reference, &reference);
        let frames = model.frames();
        let target = relative_position(&compiled, &reference, frames.workpiece, frames.tool_tcp)?;
        tasks
            .push(Arc::new(model.task(target, c).map_err(kinematics_error)?)
                as Arc<dyn KinematicTask>);
    }
    Ok((compiled, tasks, expected_max_step))
}

/**
 * Build a smooth six-revolute-joint trajectory from forward-kinematics targets.
 */
fn synthetic_trajectory(targets: usize) -> Result<TrajectoryFixture, BenchmarkError> {
    synthetic_chain_trajectory(6, targets)
}

/**
 * Build a seven-revolute redundant trajectory from forward-kinematics targets.
 */
fn synthetic_redundant_trajectory(targets: usize) -> Result<TrajectoryFixture, BenchmarkError> {
    synthetic_chain_trajectory(7, targets)
}

/**
 * Build one synthetic serial chain trajectory with a configurable joint count.
 */
fn synthetic_chain_trajectory(
    joint_count: usize,
    targets: usize,
) -> Result<TrajectoryFixture, BenchmarkError> {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder
        .add_link("trajectory-base")
        .map_err(kinematics_error)?;
    let mut parent = base;
    let mut joints = Vec::with_capacity(joint_count);
    let axes = [Vector3::unit_z(), Vector3::unit_y(), Vector3::unit_x()];
    for index in 0..joint_count {
        let link = builder
            .add_link(format!("trajectory-link-{index}"))
            .map_err(kinematics_error)?;
        let joint = builder
            .add_joint(
                parent,
                link,
                Transform3::from_translation(0.12, 0.02, 0.03).map_err(math_error)?,
                RevoluteJoint::new(axes[index % axes.len()]).map_err(kinematics_error)?,
            )
            .map_err(kinematics_error)?;
        joints.push(joint);
        parent = link;
    }
    let tcp = builder
        .add_frame(
            parent,
            "trajectory-tcp",
            Transform3::from_translation(0.1, 0.0, 0.0).map_err(math_error)?,
        )
        .map_err(kinematics_error)?;
    let compiled = builder
        .build()
        .map_err(kinematics_error)?
        .compile()
        .map_err(kinematics_error)?;
    let mut tasks = Vec::with_capacity(targets);
    let mut previous_reference = None;
    let mut expected_max_step: Scalar = 0.0;
    for index in 0..targets {
        let angle = std::f64::consts::TAU * index as Scalar / (targets - 1) as Scalar;
        let mut reference = compiled.neutral_configuration().map_err(kinematics_error)?;
        let amplitude = if joint_count > 6 { 0.06 } else { 0.2 };
        let offset = if joint_count > 6 { 0.03 } else { 0.15 };
        for (joint_index, joint) in joints.iter().enumerate() {
            let phase = joint_index as Scalar * 0.7;
            let value = offset + amplitude * (angle + phase).sin();
            reference
                .set_joint(*joint, &[value])
                .map_err(kinematics_error)?;
        }
        update_expected_step(&mut expected_max_step, &mut previous_reference, &reference);
        let target = frame_position(&compiled, &reference, tcp)?;
        tasks.push(Arc::new(PositionTask::new(tcp, target)) as Arc<dyn KinematicTask>);
    }
    Ok((compiled, tasks, expected_max_step))
}

/**
 * Track the largest scalar-coordinate change between consecutive references.
 */
fn update_expected_step(
    maximum: &mut Scalar,
    previous: &mut Option<KinematicConfiguration>,
    current: &KinematicConfiguration,
) {
    if let Some(previous) = previous {
        let mut step: Scalar = 0.0;
        for (left, right) in previous.coordinates().iter().zip(current.coordinates()) {
            step = step.max((left - right).abs());
        }
        *maximum = maximum.max(step);
        previous.clone_from(current);
    } else {
        *previous = Some(current.clone());
    }
}

/**
 * Evaluate one relative frame position at a configuration.
 */
fn relative_position(
    compiled: &CompiledKinematics,
    configuration: &KinematicConfiguration,
    reference_frame: FrameId,
    target_frame: FrameId,
) -> Result<Vector3, BenchmarkError> {
    let mut runtime = compiled.create_runtime().map_err(kinematics_error)?;
    runtime.evaluate(configuration).map_err(kinematics_error)?;
    Ok(runtime
        .relative_transform(reference_frame, target_frame)
        .map_err(kinematics_error)?
        .translation())
}

/**
 * Evaluate one absolute frame position at a configuration.
 */
fn frame_position(
    compiled: &CompiledKinematics,
    configuration: &KinematicConfiguration,
    frame: FrameId,
) -> Result<Vector3, BenchmarkError> {
    let mut runtime = compiled.create_runtime().map_err(kinematics_error)?;
    runtime.evaluate(configuration).map_err(kinematics_error)?;
    Ok(runtime
        .frame_transform(frame)
        .map_err(kinematics_error)?
        .translation())
}

/**
 * Compute the largest scalar-coordinate difference between two configurations.
 */
fn configuration_distance(
    left: &KinematicConfiguration,
    right: &KinematicConfiguration,
) -> Result<Scalar, BenchmarkError> {
    let mut maximum: Scalar = 0.0;
    for (left_value, right_value) in left.coordinates().iter().zip(right.coordinates()) {
        maximum = maximum.max((left_value - right_value).abs());
    }
    Ok(maximum)
}

/**
 * Convert one kinematic error into the benchmark error surface.
 */
fn kinematics_error(error: boundless_kinematics::KinematicsError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Convert one fixed-size math error into the benchmark error surface.
 */
fn math_error(error: boundless_kinematics::MathError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register continuous trajectory workloads.
 */
pub fn register(registry: &mut BenchmarkRegistry) -> Result<(), crate::registry::RegistryError> {
    registry.register(TrajectoryWorkload::new())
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
            iterations: 7,
            repetitions: 1,
            batch_size: 1,
            seed: 3,
            max_workload_duration_ns: 60_000_000_000,
        }
    }

    /**
     * Build parameters for one trajectory workload instance.
     */
    fn parameters(model: &str, solver: &str, path: &str) -> BenchmarkParameters {
        BenchmarkParameters::new()
            .with("model", model)
            .with("solver", solver)
            .with("path", path)
            .with("targets", 8_i64)
    }

    /**
     * Execute one complete trajectory pass and verify it.
     */
    fn run(parameters: &BenchmarkParameters) {
        let workload = TrajectoryWorkload::new();
        let settings = settings();
        let mut prepared = workload.prepare(parameters, &settings).expect("prepare");
        let limit = prepared.operation_limit().expect("limit");
        for _ in 0..limit {
            prepared.operation().expect("operation");
        }
        prepared
            .verify()
            .unwrap_or_else(|error| panic!("{parameters:?}: {error}"));
        assert!(prepared.details().is_some());
    }

    /**
     * Verify reference-model trajectories with every mathematical solver.
     */
    #[test]
    fn reference_trajectories_converge() {
        for solver in ["normal_equations_cholesky", "householder_qr", "svd"] {
            run(&parameters("bed_slinger", solver, "circle"));
            run(&parameters("cartesian_xyzc_head", solver, "circle"));
            run(&parameters("cartesian_xyzc_table", solver, "coordinated"));
        }
    }

    /**
     * Verify a straight bed-slinger trajectory and synthetic serial tracking.
     */
    #[test]
    fn straight_and_synthetic_trajectories_converge() {
        run(&parameters("bed_slinger", "svd", "straight"));
        run(&parameters(
            "synthetic_serial_6",
            "normal_equations_cholesky",
            "circle",
        ));
        run(&parameters(
            "synthetic_serial_6",
            "householder_qr",
            "circle",
        ));
        run(&parameters("synthetic_serial_6", "svd", "circle"));
        for solver in ["normal_equations_cholesky", "householder_qr", "svd"] {
            run(&parameters("synthetic_redundant", solver, "coordinated"));
        }
    }

    /**
     * Verify warm-up rejection and invalid selectors.
     */
    #[test]
    fn invalid_configuration_is_rejected() {
        let workload = TrajectoryWorkload::new();
        let mut warmup = settings();
        warmup.warmup_operations = 1;
        assert!(
            workload
                .prepare(&parameters("bed_slinger", "svd", "circle"), &warmup)
                .is_err()
        );
        assert!(
            workload
                .prepare(&parameters("unknown", "svd", "circle"), &settings())
                .is_err()
        );
    }
}
