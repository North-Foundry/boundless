use std::sync::Arc;

use boundless_kinematics::constraints::{FrameDistanceConstraint, KinematicConstraint};
use boundless_kinematics::graph::{JointControl, KinematicGraphBuilder};
use boundless_kinematics::identity::{FrameId, JointId};
use boundless_kinematics::jacobian::{
    FiniteDifferenceSteps, JacobianWorkspace, numerical_jacobian,
};
use boundless_kinematics::joints::{JointCoordinate, JointModel, RevoluteJoint, TangentKind};
use boundless_kinematics::models::BedSlinger;
use boundless_kinematics::runtime::KinematicEvaluationContext;
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolutionStatus,
    SolverWorkspace,
};
use boundless_kinematics::tasks::{KinematicTask, PositionTask, RelativePositionTask};
use boundless_kinematics::transmissions::{DirectTransmission, Transmission};
use boundless_kinematics::{
    DenseMatrix, KinematicsError, Scalar, Tolerance, Transform3, UnitQuaternion, Vector3,
};

/** A mixed translation/rotation joint implemented entirely outside the engine. */
struct ScrewSlide;

impl JointModel for ScrewSlide {
    fn position_dimension(&self) -> usize {
        1
    }

    fn tangent_dimension(&self) -> usize {
        1
    }

    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        output[0] = 0.0;
        Ok(())
    }

    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError> {
        if configuration.len() == 1 && configuration[0].is_finite() {
            Ok(())
        } else {
            Err(KinematicsError::InvalidConfiguration {
                reason: "screw slide requires one finite coordinate".to_owned(),
            })
        }
    }

    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        self.validate(configuration)?;
        let rotation = UnitQuaternion::from_axis_angle(Vector3::unit_z(), 0.5 * configuration[0])?;
        Transform3::from_translation(configuration[0], 0.0, 0.0)?
            .compose(&Transform3::from_rotation(rotation))
            .map_err(Into::into)
    }

    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(configuration)?;
        output[0] = configuration[0] + increment[0];
        Ok(())
    }

    fn difference(
        &self,
        from: &[Scalar],
        to: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.validate(from)?;
        self.validate(to)?;
        output[0] = to[0] - from[0];
        Ok(())
    }

    fn tangent_kind(&self, _index: usize) -> TangentKind {
        TangentKind::Linear
    }
}

/** A custom radial task with an independently implemented analytical Jacobian. */
struct RadiusTask {
    reference: FrameId,
    target_frame: FrameId,
    x_joint: JointId,
    y_joint: JointId,
    target: Scalar,
    scaling: Vec<Scalar>,
    tolerance: Vec<Scalar>,
}

impl RadiusTask {
    fn new(
        reference: FrameId,
        target_frame: FrameId,
        x_joint: JointId,
        y_joint: JointId,
        target: Scalar,
    ) -> Self {
        Self {
            reference,
            target_frame,
            x_joint,
            y_joint,
            target,
            scaling: vec![1.0],
            tolerance: vec![1e-6],
        }
    }
}

impl KinematicTask for RadiusTask {
    fn dimension(&self) -> usize {
        1
    }

    fn validate(
        &self,
        kinematics: &boundless_kinematics::compiler::CompiledKinematics,
    ) -> Result<(), KinematicsError> {
        kinematics.frame(self.reference)?;
        kinematics.frame(self.target_frame)?;
        kinematics.joint(self.x_joint)?;
        kinematics.joint(self.y_joint)?;
        Ok(())
    }

    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        let relative = context.relative_to(
            boundless_kinematics::runtime::FrameReference::Frame(self.reference),
            self.target_frame,
        )?;
        output[0] = relative.translation().norm()?;
        Ok(())
    }

    fn residual(&self, current: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        output[0] = current[0] - self.target;
        Ok(())
    }

    fn residual_scaling(&self) -> &[Scalar] {
        &self.scaling
    }

    fn residual_tolerance(&self) -> &[Scalar] {
        &self.tolerance
    }

    fn analytic_jacobian(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut DenseMatrix,
        row_offset: usize,
    ) -> Result<bool, KinematicsError> {
        let relative = context.relative_to(
            boundless_kinematics::runtime::FrameReference::Frame(self.reference),
            self.target_frame,
        )?;
        let x = relative.translation().x();
        let y = relative.translation().y();
        let radius = relative.translation().norm()?;
        if radius == 0.0 {
            return Ok(false);
        }
        let x_column = context
            .kinematics()
            .joint(self.x_joint)?
            .tangent_range()
            .start;
        let y_column = context
            .kinematics()
            .joint(self.y_joint)?
            .tangent_range()
            .start;
        output.set(row_offset, x_column, x / radius)?;
        output.set(row_offset, y_column, y / radius)?;
        Ok(true)
    }
}

/** A custom hard constraint `q_x - target = 0`. */
struct JointTargetConstraint {
    joint: JointId,
    target: Scalar,
}

impl KinematicConstraint for JointTargetConstraint {
    fn dimension(&self) -> usize {
        1
    }

    fn validate(
        &self,
        kinematics: &boundless_kinematics::compiler::CompiledKinematics,
    ) -> Result<(), KinematicsError> {
        kinematics.joint(self.joint)?;
        Ok(())
    }

    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        output[0] = context.joint_coordinate(self.joint, 0)? - self.target;
        Ok(())
    }
}

/** A custom affine transmission `q = ratio * a + offset`. */
struct GearTransmission {
    ratio: Scalar,
    offset: Scalar,
}

impl Transmission for GearTransmission {
    fn input_dimension(&self) -> usize {
        1
    }

    fn output_dimension(&self) -> usize {
        1
    }

    fn apply(&self, actuator: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        output[0] = actuator[0] * self.ratio + self.offset;
        Ok(())
    }

    fn apply_inverse(
        &self,
        joint: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        if self.ratio == 0.0 {
            return Err(KinematicsError::UnsupportedTransmissionInverse {
                reason: "zero gear ratio".to_owned(),
            });
        }
        output[0] = (joint[0] - self.offset) / self.ratio;
        Ok(())
    }
}

/** A deliberately simple external coordinate-descent inverse solver. */
struct CoordinateDescentSolver;

impl KinematicSolver for CoordinateDescentSolver {
    fn solve(
        &self,
        problem: &KinematicProblem,
        _workspace: &mut SolverWorkspace,
        output: &mut KinematicSolution,
    ) -> Result<(), KinematicsError> {
        problem.validate()?;
        let compiled = problem.kinematics().clone();
        let mut runtime = compiled.create_runtime()?;
        let dimension = problem.task().dimension();
        let mut values = vec![0.0; dimension];
        let mut residual = vec![0.0; dimension];
        let mut configuration = problem.seed().clone();
        runtime.evaluate_task_into(problem.task(), &configuration, &mut values, &mut residual)?;
        let initial = norm(&residual);
        let mut current = norm(&residual);
        let mut iterations = 0usize;
        while !within_tolerance(problem.task(), &residual) && iterations < 2_000 {
            let mut improved = false;
            for tangent_index in problem.active_tangent_indices() {
                for direction in [1.0, -1.0] {
                    let mut increments = vec![0.0; compiled.tangent_dimension()];
                    increments[*tangent_index] = 0.25 * direction;
                    let Ok(candidate) = configuration.integrated(&increments) else {
                        continue;
                    };
                    if runtime
                        .evaluate_task_into(problem.task(), &candidate, &mut values, &mut residual)
                        .is_err()
                    {
                        continue;
                    }
                    let candidate_norm = norm(&residual);
                    if candidate_norm < current {
                        configuration = candidate;
                        current = candidate_norm;
                        improved = true;
                        break;
                    }
                }
                if improved {
                    break;
                }
            }
            if !improved {
                break;
            }
            iterations += 1;
        }
        if within_tolerance(problem.task(), &residual) {
            *output = KinematicSolution::from_parts(
                boundless_kinematics::solvers::KinematicSolutionParts {
                    status: SolutionStatus::Converged,
                    configuration: Some(configuration),
                    iterations,
                    initial_residual_norm: initial,
                    final_residual_norm: current,
                    scaled_residual_norm: current,
                    residuals: residual,
                    constraint_violation: None,
                },
            );
            Ok(())
        } else {
            *output = KinematicSolution::from_parts(
                boundless_kinematics::solvers::KinematicSolutionParts {
                    status: SolutionStatus::Stalled,
                    configuration: None,
                    iterations,
                    initial_residual_norm: initial,
                    final_residual_norm: current,
                    scaled_residual_norm: current,
                    residuals: residual,
                    constraint_violation: None,
                },
            );
            Err(KinematicsError::SolverStalled {
                iteration: iterations,
                residual: current,
            })
        }
    }
}

fn norm(values: &[Scalar]) -> Scalar {
    values
        .iter()
        .map(|value| value * value)
        .sum::<Scalar>()
        .sqrt()
}

fn within_tolerance(task: &dyn KinematicTask, residual: &[Scalar]) -> bool {
    residual
        .iter()
        .zip(task.residual_tolerance())
        .all(|(value, tolerance)| value.abs() <= *tolerance)
}

#[test]
fn external_joint_model_evaluates_forward_and_numerical_derivatives() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let tool = builder.add_link("tool").expect("tool");
    let joint = builder
        .add_joint(base, tool, Transform3::identity(), ScrewSlide)
        .expect("joint");
    let frame = builder
        .add_frame(
            tool,
            "offset-frame",
            Transform3::from_translation(1.0, 0.0, 0.0).expect("offset"),
        )
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration.set_joint(joint, &[0.4]).expect("set");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    let expected = Transform3::from_translation(0.4, 0.0, 0.0)
        .expect("translation")
        .compose(&Transform3::from_rotation(
            UnitQuaternion::from_axis_angle(Vector3::unit_z(), 0.2).expect("rotation"),
        ))
        .expect("compose")
        .transform_point(Vector3::new(1.0, 0.0, 0.0).expect("point"))
        .expect("point");
    let actual = runtime
        .frame_transform(frame)
        .expect("frame")
        .transform_point(Vector3::zero())
        .expect("point");
    assert!(
        actual.approximately_equals(&expected, Tolerance::new(1e-12, 1e-12).expect("tolerance"))
    );
    let task = PositionTask::new(frame, Vector3::zero());
    let tangent = compiled.joint(joint).expect("joint").tangent_range().start;
    let mut jacobian_workspace = JacobianWorkspace::new(compiled.clone(), 3).expect("workspace");
    let mut jacobian = DenseMatrix::zeros(3, 1).expect("matrix");
    numerical_jacobian(
        &compiled,
        &task,
        &configuration,
        &[tangent],
        FiniteDifferenceSteps::defaults(),
        &mut jacobian_workspace,
        &mut jacobian,
    )
    .expect("jacobian");
    assert!((jacobian.value(0, 0).expect("entry") - (1.0 - 0.5 * 0.2_f64.sin())).abs() < 1e-4);
    assert!((jacobian.value(1, 0).expect("entry") - 0.5 * 0.2_f64.cos()).abs() < 1e-4);
    assert!(jacobian.value(2, 0).expect("entry").abs() < 1e-4);
}

/** Build a two-axis XY graph with frames and typed handles. */
fn xy_graph() -> (
    boundless_kinematics::compiler::CompiledKinematics,
    JointId,
    JointId,
    FrameId,
    FrameId,
) {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let x_carriage = builder.add_link("x").expect("x");
    let y_carriage = builder.add_link("y").expect("y");
    let x = builder
        .add_joint(
            base,
            x_carriage,
            Transform3::identity(),
            boundless_kinematics::joints::PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("x");
    let y = builder
        .add_joint(
            x_carriage,
            y_carriage,
            Transform3::identity(),
            boundless_kinematics::joints::PrismaticJoint::new(Vector3::unit_y()).expect("joint"),
        )
        .expect("y");
    let base_frame = builder
        .add_frame(base, "base-frame", Transform3::identity())
        .expect("base frame");
    let tcp = builder
        .add_frame(y_carriage, "tcp", Transform3::identity())
        .expect("tcp");
    (
        builder.build().expect("graph").compile().expect("compile"),
        x,
        y,
        base_frame,
        tcp,
    )
}

#[test]
fn external_task_participates_with_analytical_and_numerical_jacobians() {
    let (compiled, x, y, base_frame, tcp) = xy_graph();
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration.set_joint(x, &[3.0]).expect("x");
    configuration.set_joint(y, &[4.0]).expect("y");
    let task = RadiusTask::new(base_frame, tcp, x, y, 6.0);
    let mut runtime = compiled.create_runtime().expect("runtime");
    let mut analytical = DenseMatrix::zeros(1, 2).expect("matrix");
    assert!(
        runtime
            .evaluate_analytic_jacobian_into(&task, &configuration, &mut analytical)
            .expect("analytical")
    );
    let mut numerical = DenseMatrix::zeros(1, 2).expect("matrix");
    let mut workspace = JacobianWorkspace::new(compiled.clone(), 1).expect("workspace");
    numerical_jacobian(
        &compiled,
        &task,
        &configuration,
        &[0, 1],
        FiniteDifferenceSteps::defaults(),
        &mut workspace,
        &mut numerical,
    )
    .expect("numerical");
    for column in 0..2 {
        let analytical = analytical.value(0, column).expect("analytical entry");
        let numerical = numerical.value(0, column).expect("numerical entry");
        assert!((analytical - numerical).abs() < 1e-5);
    }
    let seed = compiled.neutral_configuration().expect("neutral");
    let mut seed = seed;
    seed.set_joint(x, &[3.0]).expect("seed x");
    seed.set_joint(y, &[4.0]).expect("seed y");
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut solver_workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut solver_workspace, &mut solution)
        .expect("solve");
    assert!(solution.final_residual_norm() < 1e-6);
    let solved = solution.configuration().expect("configuration");
    let mut solved_runtime = problem.kinematics().create_runtime().expect("runtime");
    let mut values = [0.0];
    let mut residual = [0.0];
    solved_runtime
        .evaluate_task_into(problem.task(), solved, &mut values, &mut residual)
        .expect("evaluate");
    assert!((values[0] - 6.0).abs() < 1e-5, "radius {}", values[0]);
}

#[test]
fn external_constraint_evaluates_and_composition_rejects_remapping() {
    let compiled = {
        let mut builder = KinematicGraphBuilder::new();
        let base = builder.add_link("base").expect("base");
        let slide = builder.add_link("slide").expect("slide");
        let joint = builder
            .add_joint(
                base,
                slide,
                Transform3::identity(),
                boundless_kinematics::joints::PrismaticJoint::new(Vector3::unit_x())
                    .expect("joint"),
            )
            .expect("joint");
        builder
            .add_constraint("x-target", JointTargetConstraint { joint, target: 2.0 })
            .expect("constraint");
        let graph = builder.build().expect("graph");
        let compiled = graph.compile().expect("compile");
        let mut configuration = compiled.neutral_configuration().expect("neutral");
        configuration.set_joint(joint, &[2.0]).expect("set");
        let mut runtime = compiled.create_runtime().expect("runtime");
        assert!(
            runtime
                .constraints_satisfied(&configuration, 1e-9)
                .expect("satisfied")
        );
        configuration.set_joint(joint, &[3.0]).expect("set");
        let values = runtime.constraint_values(&configuration).expect("values");
        assert!((values[0] - 1.0).abs() < 1e-9);
        assert!(
            !runtime
                .constraints_satisfied(&configuration, 1e-9)
                .expect("satisfied")
        );

        let mut host = KinematicGraphBuilder::new();
        let root = host.add_link("host-root").expect("root");
        assert!(matches!(
            host.insert_graph(&graph, root, Transform3::identity()),
            Err(KinematicsError::UnsupportedTopology { .. })
        ));
        assert!(host.build().is_ok(), "host state must remain unchanged");
        compiled
    };
    assert_eq!(compiled.constraint_dimension(), 1);
}

#[test]
fn external_transmission_maps_actuator_and_inverse() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    let joint = builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            boundless_kinematics::joints::PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let actuator = builder.add_actuator("gear-actuator", 1).expect("actuator");
    let target =
        boundless_kinematics::graph::JointCoordinateTarget::new(joint, 0, 1).expect("target");
    builder
        .add_transmission(
            actuator,
            GearTransmission {
                ratio: 2.0,
                offset: 1.0,
            },
            vec![target],
        )
        .expect("transmission");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration
        .set_actuator_coordinates(actuator, &[2.0])
        .expect("actuator");
    assert_eq!(
        configuration.joint_coordinates(joint).expect("joint"),
        &[5.0]
    );
    assert_eq!(
        configuration
            .actuator_coordinates(actuator)
            .expect("actuator"),
        Some(&[2.0][..])
    );
    let transmission = GearTransmission {
        ratio: 2.0,
        offset: 1.0,
    };
    let mut inverse = [0.0];
    transmission
        .apply_inverse(&[5.0], &mut inverse)
        .expect("inverse");
    assert!((inverse[0] - 2.0).abs() < 1e-12);
}

#[test]
fn external_solver_solves_a_reachable_target() {
    let model = BedSlinger::builder().build().expect("model");
    let compiled = model.compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = model.position_task(Vector3::new(8.0, 3.0, 2.0).expect("target"));
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled.clone()).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    CoordinateDescentSolver
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    assert_eq!(solution.status(), SolutionStatus::Converged);
    assert!(solution.final_residual_norm() < 1e-6);
}

#[test]
fn built_in_constraint_remapping_participates_in_composition() {
    let mut subgraph = KinematicGraphBuilder::new();
    let base = subgraph.add_link("sub-base").expect("base");
    let slide = subgraph.add_link("sub-slide").expect("slide");
    let joint = subgraph
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            boundless_kinematics::joints::PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let first = subgraph
        .add_frame(base, "first", Transform3::identity())
        .expect("first");
    let second = subgraph
        .add_frame(
            slide,
            "second",
            Transform3::from_translation(1.0, 0.0, 0.0).expect("offset"),
        )
        .expect("second");
    subgraph
        .add_constraint(
            "distance",
            FrameDistanceConstraint::new(first, second, 1.0).expect("constraint"),
        )
        .expect("mount");
    let subgraph = subgraph.build().expect("subgraph");
    let mut host = KinematicGraphBuilder::new();
    let root = host.add_link("host-root").expect("root");
    let mapping = host
        .insert_graph(&subgraph, root, Transform3::identity())
        .expect("insert");
    let _ = mapping.joint(joint).expect("mapped joint");
    let compiled = host.build().expect("host").compile().expect("compile");
    assert_eq!(compiled.constraint_dimension(), 1);
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    let mut runtime = compiled.create_runtime().expect("runtime");
    assert!(
        runtime
            .constraints_satisfied(&configuration, 1e-9)
            .expect("satisfied")
    );
    configuration
        .set_joint(mapping.joint(joint).expect("joint"), &[3.0])
        .expect("set");
    assert!(
        !runtime
            .constraints_satisfied(&configuration, 1e-9)
            .expect("satisfied")
    );
}

#[test]
fn six_revolute_serial_chain_supports_rectangular_jacobian_and_inverse() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("chain-base").expect("base");
    let mut parent = base;
    let mut joints = Vec::new();
    let axes = [Vector3::unit_z(), Vector3::unit_y(), Vector3::unit_z()];
    for index in 0..6usize {
        let link = builder
            .add_link(format!("chain-link-{index}"))
            .expect("link");
        let placement = Transform3::from_translation(0.15, 0.0, 0.2).expect("placement");
        let joint = builder
            .add_joint(
                parent,
                link,
                placement,
                RevoluteJoint::new(axes[index % axes.len()]).expect("joint"),
            )
            .expect("joint");
        joints.push(joint);
        parent = link;
    }
    let tcp = builder
        .add_frame(
            parent,
            "chain-tcp",
            Transform3::from_translation(0.1, 0.0, 0.0).expect("tcp offset"),
        )
        .expect("tcp");
    let base_frame = builder
        .add_frame(base, "chain-base-frame", Transform3::identity())
        .expect("base frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut reference = compiled.neutral_configuration().expect("neutral");
    for (index, joint) in joints.iter().enumerate() {
        reference
            .set_joint(*joint, &[0.08 * (index as Scalar + 1.0)])
            .expect("reference");
    }
    let mut reference_runtime = compiled.create_runtime().expect("runtime");
    reference_runtime.evaluate(&reference).expect("evaluate");
    let target = reference_runtime
        .relative_transform(base_frame, tcp)
        .expect("relative")
        .translation();
    let task = RelativePositionTask::new(base_frame, tcp, target);
    let active = (0..6)
        .map(|index| {
            compiled
                .joint(joints[index])
                .expect("joint")
                .tangent_range()
                .start
        })
        .collect::<Vec<_>>();
    let seed = compiled.neutral_configuration().expect("neutral");
    let problem = KinematicProblem::new(compiled.clone(), task, seed)
        .expect("problem")
        .with_active_tangent_indices(active.clone())
        .expect("active");
    let mut jacobian_workspace =
        JacobianWorkspace::new(compiled.clone(), 3).expect("jacobian workspace");
    let mut jacobian = DenseMatrix::zeros(3, 6).expect("jacobian");
    numerical_jacobian(
        &compiled,
        problem.task(),
        problem.seed(),
        &active,
        FiniteDifferenceSteps::defaults(),
        &mut jacobian_workspace,
        &mut jacobian,
    )
    .expect("jacobian");
    assert_eq!(jacobian.rows(), 3);
    assert_eq!(jacobian.columns(), 6);
    assert!(jacobian.values().iter().all(|value| value.is_finite()));
    let mut workspace = SolverWorkspace::new(compiled.clone()).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    assert!(
        solution.final_residual_norm() < 1e-6,
        "residual {}",
        solution.final_residual_norm()
    );

    let mut second_reference = compiled.neutral_configuration().expect("neutral");
    for (index, joint) in joints.iter().enumerate() {
        second_reference
            .set_joint(*joint, &[0.05 * (index as Scalar + 1.0)])
            .expect("second reference");
    }
    reference_runtime
        .evaluate(&second_reference)
        .expect("second reference evaluate");
    let second_target = reference_runtime
        .relative_transform(base_frame, tcp)
        .expect("second relative")
        .translation();
    let second_task = RelativePositionTask::new(base_frame, tcp, second_target);
    let second_problem = KinematicProblem::new(
        compiled.clone(),
        second_task,
        compiled.neutral_configuration().expect("neutral"),
    )
    .expect("second problem")
    .with_active_tangent_indices(active)
    .expect("second active");
    let mut second_solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&second_problem, &mut workspace, &mut second_solution)
        .expect("second solve");
    assert!(second_solution.final_residual_norm() < 1e-6);
}

#[test]
fn floating_joint_dimensions_work_in_graph_and_runtime() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let body = builder.add_link("body").expect("body");
    let joint = builder
        .add_joint(
            base,
            body,
            Transform3::identity(),
            boundless_kinematics::joints::FloatingJoint::new(),
        )
        .expect("joint");
    let frame = builder
        .add_frame(body, "body-frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    assert_eq!(compiled.position_dimension(), 7);
    assert_eq!(compiled.tangent_dimension(), 6);
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration
        .set_joint(joint, &[1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0])
        .expect("floating configuration");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    let position = runtime.frame_transform(frame).expect("frame").translation();
    assert!(position.approximately_equals(
        &Vector3::new(1.0, 2.0, 3.0).expect("reference"),
        Tolerance::new(1e-12, 1e-12).expect("tolerance")
    ));
    assert!(matches!(
        configuration.set_joint(joint, &[0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0]),
        Err(KinematicsError::Math(
            boundless_kinematics::MathError::InvalidQuaternion
        ))
    ));
}

#[test]
fn direct_transmission_contract_is_exposed() {
    let transmission = DirectTransmission::new(2).expect("transmission");
    let mut output = [0.0; 2];
    transmission
        .apply(&[4.0, -2.0], &mut output)
        .expect("apply");
    assert_eq!(output, [4.0, -2.0]);
    assert_eq!(transmission.input_dimension(), 2);
    assert_eq!(transmission.output_dimension(), 2);
    let _ = Arc::new(transmission);
    let _ = JointControl::Active;
    let _ = JointCoordinate::new;
}
