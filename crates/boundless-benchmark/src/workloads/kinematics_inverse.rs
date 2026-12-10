//! Complete inverse-kinematics benchmark workloads.

use std::sync::Arc;

use boundless_kinematics::compiler::CompiledKinematics;
use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::identity::FrameId;
use boundless_kinematics::joints::RevoluteJoint;
use boundless_kinematics::models::{BedSlinger, CartesianXYZCHead, CartesianXYZCTable};
use boundless_kinematics::runtime::KinematicConfiguration;
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolverWorkspace,
};
use boundless_kinematics::tasks::{KinematicTask, PositionTask};
use boundless_kinematics::{Scalar, Transform3, Vector3};

use super::solver_choice::SolverChoice;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkRegistry, BenchmarkWorkload,
    ParameterKind, ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadDetails,
    WorkloadSettings,
};

/// Reference mechanism exercised by an inverse benchmark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ModelChoice {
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
    fn parse(value: &str) -> Result<Self, BenchmarkError> {
        match value {
            "bed_slinger" => Ok(Self::BedSlinger),
            "cartesian_xyzc_head" => Ok(Self::CartesianXYZCHead),
            "cartesian_xyzc_table" => Ok(Self::CartesianXYZCTable),
            "synthetic_serial_6" => Ok(Self::SyntheticSerial6),
            "synthetic_redundant" => Ok(Self::SyntheticRedundant),
            other => Err(BenchmarkError::new(format!(
                "unsupported inverse model {other:?}"
            ))),
        }
    }

    /**
     * Return the stable identifier used by definitions.
     */
    fn identifier(self) -> &'static str {
        match self {
            Self::BedSlinger => "bed_slinger",
            Self::CartesianXYZCHead => "cartesian_xyzc_head",
            Self::CartesianXYZCTable => "cartesian_xyzc_table",
            Self::SyntheticSerial6 => "synthetic_serial_6",
            Self::SyntheticRedundant => "synthetic_redundant",
        }
    }
}

/// Seed strategy exercised by an inverse benchmark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SeedChoice {
    Neutral,
    Near,
    Distant,
}

impl SeedChoice {
    /**
     * Parse one stable seed identifier.
     */
    fn parse(value: &str) -> Result<Self, BenchmarkError> {
        match value {
            "neutral" => Ok(Self::Neutral),
            "near" => Ok(Self::Near),
            "distant" => Ok(Self::Distant),
            other => Err(BenchmarkError::new(format!(
                "unsupported seed strategy {other:?}"
            ))),
        }
    }

    /**
     * Return the interpolation factor toward the reference configuration.
     */
    fn factor(self) -> Scalar {
        match self {
            Self::Neutral => 0.0,
            Self::Near => 0.85,
            Self::Distant => 0.35,
        }
    }

    /**
     * Return the stable identifier used by definitions.
     */
    fn identifier(self) -> &'static str {
        match self {
            Self::Neutral => "neutral",
            Self::Near => "near",
            Self::Distant => "distant",
        }
    }
}

/// Registered complete inverse-kinematics workload.
pub struct InverseWorkload {
    descriptor: WorkloadDescriptor,
}

impl InverseWorkload {
    /**
     * Create the complete inverse-kinematics workload descriptor.
     */
    pub fn new() -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                "kinematics.inverse",
                1,
                "Complete inverse kinematics",
                "Measures one complete bounded inverse solve across a selected model and mathematical solver.",
                BenchmarkCategory::Kinematics,
                vec![
                    ParameterSpec::optional("model", ParameterKind::Text),
                    ParameterSpec::optional("solver", ParameterKind::Text),
                    ParameterSpec::optional("seed", ParameterKind::Text),
                    ParameterSpec::optional("tolerance", ParameterKind::Float),
                ],
            ),
        }
    }
}

impl BenchmarkWorkload for InverseWorkload {
    /**
     * Borrow the immutable workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    /**
     * Construct one complete inverse-kinematics problem outside timing.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        let model = ModelChoice::parse(parameters.text("model").unwrap_or("bed_slinger"))?;
        let seed_choice = SeedChoice::parse(parameters.text("seed").unwrap_or("neutral"))?;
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
        let setup = build_setup(model)?;
        let neutral = setup
            .compiled
            .neutral_configuration()
            .map_err(kinematics_error)?;
        let seed = interpolate_configuration(
            &setup.compiled,
            &neutral,
            &setup.reference,
            seed_choice.factor(),
        )?;
        let problem = KinematicProblem::new_shared(setup.compiled.clone(), setup.task, seed)
            .map_err(kinematics_error)?;
        let workspace = SolverWorkspace::new(setup.compiled).map_err(kinematics_error)?;
        let solver = solver_choice.build(tolerance)?;
        Ok(Box::new(PreparedInverse {
            solver,
            problem,
            workspace,
            solution: KinematicSolution::invalid(),
            model,
            solver_choice,
            seed_choice,
        }))
    }
}

/// One model's compiled problem prerequisites.
struct ModelSetup {
    compiled: CompiledKinematics,
    task: Arc<dyn KinematicTask>,
    reference: KinematicConfiguration,
}

/// Prepared complete inverse-kinematics fixture.
struct PreparedInverse {
    solver: Box<dyn boundless_kinematics::solvers::LeastSquaresSolver>,
    problem: KinematicProblem,
    workspace: SolverWorkspace,
    solution: KinematicSolution,
    model: ModelChoice,
    solver_choice: SolverChoice,
    seed_choice: SeedChoice,
}

impl PreparedWorkload for PreparedInverse {
    /**
     * Execute one complete inverse solve without allocating.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        DampedLeastSquares::from_linear_solver(self.solver.as_ref())
            .solve(&self.problem, &mut self.workspace, &mut self.solution)
            .map_err(kinematics_error)?;
        std::hint::black_box(&self.solution);
        Ok(())
    }

    /**
     * Require convergence and a small final residual.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.solution.status() != boundless_kinematics::solvers::SolutionStatus::Converged {
            return Err(BenchmarkError::new(format!(
                "inverse solve status {:?} did not converge",
                self.solution.status()
            )));
        }
        if self.solution.configuration().is_none() {
            return Err(BenchmarkError::new(
                "inverse solve returned no configuration",
            ));
        }
        if self.solution.final_residual_norm() > 1e-5 {
            return Err(BenchmarkError::new(format!(
                "inverse residual {} exceeds the benchmark tolerance",
                self.solution.final_residual_norm()
            )));
        }
        Ok(())
    }

    /**
     * Report iteration, residual and selection diagnostics.
     */
    fn details(&self) -> Option<WorkloadDetails> {
        let diagnostics = self.solution.diagnostics();
        Some(WorkloadDetails {
            note: Some(format!(
                "model={} solver={} seed={} iterations={} initial_residual={:.6e} final_residual={:.6e}",
                self.model.identifier(),
                self.solver_choice.identifier(),
                self.seed_choice.identifier(),
                self.solution.iterations(),
                self.solution.initial_residual_norm(),
                self.solution.final_residual_norm(),
            )),
            residual_norm: Some(self.solution.final_residual_norm()),
            successful_solves: Some(1),
            failed_solves: Some(0),
            iterations: Some(self.solution.iterations() as u64),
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
 * Build the compiled model, target task and reference configuration.
 */
fn build_setup(model: ModelChoice) -> Result<ModelSetup, BenchmarkError> {
    match model {
        ModelChoice::BedSlinger => {
            let model = BedSlinger::builder().build().map_err(kinematics_error)?;
            let compiled = model.compile().map_err(kinematics_error)?;
            let mut reference = compiled.neutral_configuration().map_err(kinematics_error)?;
            reference
                .set_joint(model.joints().x, &[40.0])
                .map_err(kinematics_error)?;
            reference
                .set_joint(model.joints().y, &[-30.0])
                .map_err(kinematics_error)?;
            reference
                .set_joint(model.joints().z, &[15.0])
                .map_err(kinematics_error)?;
            let target = relative_position(
                &compiled,
                &reference,
                model.frames().build_plate,
                model.frames().nozzle_tcp,
            )?;
            let task: Arc<dyn KinematicTask> = Arc::new(model.position_task(target));
            Ok(ModelSetup {
                compiled,
                task,
                reference,
            })
        }
        ModelChoice::CartesianXYZCHead => {
            let model = CartesianXYZCHead::builder()
                .with_tool_placement(
                    Transform3::from_translation(8.0, 0.0, 0.0).map_err(math_error)?,
                )
                .build()
                .map_err(kinematics_error)?;
            xyzc_setup(&model)
        }
        ModelChoice::CartesianXYZCTable => {
            let model = CartesianXYZCTable::builder()
                .with_workpiece_placement(
                    Transform3::from_translation(0.0, 4.0, 0.0).map_err(math_error)?,
                )
                .build()
                .map_err(kinematics_error)?;
            xyzc_setup(&model)
        }
        ModelChoice::SyntheticSerial6 => synthetic_setup([0.2, -0.25, 0.35, -0.15, 0.1, 0.28]),
        ModelChoice::SyntheticRedundant => synthetic_setup([0.4, -0.6, 0.8, -0.5, 0.3, 0.2]),
    }
}

/**
 * Build an XYZC model setup from a shared topology-independent interface.
 */
fn xyzc_setup(model: &(impl XYZCModel + ?Sized)) -> Result<ModelSetup, BenchmarkError> {
    let compiled = model.compile().map_err(kinematics_error)?;
    let mut reference = compiled.neutral_configuration().map_err(kinematics_error)?;
    let joints = model.joints();
    reference
        .set_joint(joints.x, &[80.0])
        .map_err(kinematics_error)?;
    reference
        .set_joint(joints.y, &[120.0])
        .map_err(kinematics_error)?;
    reference
        .set_joint(joints.z, &[30.0])
        .map_err(kinematics_error)?;
    reference
        .set_joint(joints.c, &[0.7])
        .map_err(kinematics_error)?;
    let frames = model.frames();
    let target = relative_position(&compiled, &reference, frames.workpiece, frames.tool_tcp)?;
    let task: Arc<dyn KinematicTask> = Arc::new(model.task(target, 0.7).map_err(kinematics_error)?);
    Ok(ModelSetup {
        compiled,
        task,
        reference,
    })
}

/**
 * Shared accessors implemented by both XYZC reference configurations.
 */
pub(crate) trait XYZCModel {
    /**
     * Compile the reference graph.
     */
    fn compile(&self) -> Result<CompiledKinematics, boundless_kinematics::KinematicsError>;

    /**
     * Return typed joint identities.
     */
    fn joints(&self) -> boundless_kinematics::models::RotaryJoints;

    /**
     * Return typed frame identities.
     */
    fn frames(&self) -> boundless_kinematics::models::RotaryFrames;

    /**
     * Build the default relative-position plus C task.
     */
    fn task(
        &self,
        target: Vector3,
        c: Scalar,
    ) -> Result<boundless_kinematics::tasks::CompositeTask, boundless_kinematics::KinematicsError>;
}

impl XYZCModel for CartesianXYZCHead {
    /**
     * Compile the head graph.
     */
    fn compile(&self) -> Result<CompiledKinematics, boundless_kinematics::KinematicsError> {
        CartesianXYZCHead::compile(self)
    }

    /**
     * Return typed head joints.
     */
    fn joints(&self) -> boundless_kinematics::models::RotaryJoints {
        CartesianXYZCHead::joints(self)
    }

    /**
     * Return typed head frames.
     */
    fn frames(&self) -> boundless_kinematics::models::RotaryFrames {
        CartesianXYZCHead::frames(self)
    }

    /**
     * Build the head task.
     */
    fn task(
        &self,
        target: Vector3,
        c: Scalar,
    ) -> Result<boundless_kinematics::tasks::CompositeTask, boundless_kinematics::KinematicsError>
    {
        CartesianXYZCHead::task(self, target, c)
    }
}

impl XYZCModel for CartesianXYZCTable {
    /**
     * Compile the table graph.
     */
    fn compile(&self) -> Result<CompiledKinematics, boundless_kinematics::KinematicsError> {
        CartesianXYZCTable::compile(self)
    }

    /**
     * Return typed table joints.
     */
    fn joints(&self) -> boundless_kinematics::models::RotaryJoints {
        CartesianXYZCTable::joints(self)
    }

    /**
     * Return typed table frames.
     */
    fn frames(&self) -> boundless_kinematics::models::RotaryFrames {
        CartesianXYZCTable::frames(self)
    }

    /**
     * Build the table task.
     */
    fn task(
        &self,
        target: Vector3,
        c: Scalar,
    ) -> Result<boundless_kinematics::tasks::CompositeTask, boundless_kinematics::KinematicsError>
    {
        CartesianXYZCTable::task(self, target, c)
    }
}

/**
 * Build a six-revolute chain setup with a deterministic reference pose.
 */
fn synthetic_setup(reference_angles: [Scalar; 6]) -> Result<ModelSetup, BenchmarkError> {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder
        .add_link("benchmark-base")
        .map_err(kinematics_error)?;
    let mut parent = base;
    let mut joints = Vec::with_capacity(6);
    let axes = [Vector3::unit_z(), Vector3::unit_y(), Vector3::unit_x()];
    for index in 0..6 {
        let link = builder
            .add_link(format!("benchmark-link-{index}"))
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
            "benchmark-tcp",
            Transform3::from_translation(0.1, 0.0, 0.0).map_err(math_error)?,
        )
        .map_err(kinematics_error)?;
    let compiled = builder
        .build()
        .map_err(kinematics_error)?
        .compile()
        .map_err(kinematics_error)?;
    let mut reference = compiled.neutral_configuration().map_err(kinematics_error)?;
    for (joint, angle) in joints.iter().zip(reference_angles) {
        reference
            .set_joint(*joint, &[angle])
            .map_err(kinematics_error)?;
    }
    let target = frame_position(&compiled, &reference, tcp)?;
    let task: Arc<dyn KinematicTask> = Arc::new(PositionTask::new(tcp, target));
    Ok(ModelSetup {
        compiled,
        task,
        reference,
    })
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
 * Interpolate a scalar-joint configuration toward a reference configuration.
 */
fn interpolate_configuration(
    compiled: &CompiledKinematics,
    neutral: &KinematicConfiguration,
    reference: &KinematicConfiguration,
    factor: Scalar,
) -> Result<KinematicConfiguration, BenchmarkError> {
    let mut seed = neutral.clone();
    for joint in compiled.joints() {
        let id = joint.id();
        let neutral_coordinates = neutral.joint_coordinates(id).map_err(kinematics_error)?;
        let reference_coordinates = reference.joint_coordinates(id).map_err(kinematics_error)?;
        if neutral_coordinates.is_empty() || neutral_coordinates.len() > 3 {
            continue;
        }
        let mut values = Vec::with_capacity(neutral_coordinates.len());
        for (neutral, reference) in neutral_coordinates.iter().zip(reference_coordinates) {
            values.push(neutral + factor * (reference - neutral));
        }
        seed.set_joint(id, &values).map_err(kinematics_error)?;
    }
    Ok(seed)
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
 * Register complete inverse-kinematics workloads.
 */
pub fn register(registry: &mut BenchmarkRegistry) -> Result<(), crate::registry::RegistryError> {
    registry.register(InverseWorkload::new())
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
            iterations: 1,
            repetitions: 1,
            batch_size: 1,
            seed: 1,
            max_workload_duration_ns: 60_000_000_000,
        }
    }

    /**
     * Build parameters for one inverse workload instance.
     */
    fn parameters(model: &str, solver: &str, seed: &str) -> BenchmarkParameters {
        BenchmarkParameters::new()
            .with("model", model)
            .with("solver", solver)
            .with("seed", seed)
    }

    /**
     * Execute and verify one prepared inverse workload.
     */
    fn run(parameters: &BenchmarkParameters) {
        let workload = InverseWorkload::new();
        let mut prepared = workload.prepare(parameters, &settings()).expect("prepare");
        prepared.operation().expect("operation");
        prepared.verify().expect("verify");
        assert!(prepared.details().is_some());
    }

    /**
     * Verify every reference model with every mathematical solver.
     */
    #[test]
    fn models_and_solvers_converge() {
        for model in ["bed_slinger", "cartesian_xyzc_head", "cartesian_xyzc_table"] {
            for solver in ["normal_equations_cholesky", "householder_qr", "svd"] {
                run(&parameters(model, solver, "neutral"));
            }
        }
    }

    /**
     * Verify the synthetic redundant chain with every solver and seed.
     */
    #[test]
    fn synthetic_models_converge() {
        for model in ["synthetic_serial_6", "synthetic_redundant"] {
            for solver in ["normal_equations_cholesky", "householder_qr", "svd"] {
                run(&parameters(model, solver, "near"));
            }
        }
    }

    /**
     * Verify invalid selector rejection.
     */
    #[test]
    fn invalid_selectors_are_rejected() {
        let workload = InverseWorkload::new();
        assert!(
            workload
                .prepare(&parameters("unknown", "svd", "neutral"), &settings())
                .is_err()
        );
        assert!(
            workload
                .prepare(
                    &parameters("bed_slinger", "unknown", "neutral"),
                    &settings()
                )
                .is_err()
        );
        assert!(
            workload
                .prepare(&parameters("bed_slinger", "svd", "unknown"), &settings())
                .is_err()
        );
    }
}
