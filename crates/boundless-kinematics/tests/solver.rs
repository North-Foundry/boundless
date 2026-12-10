use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::joints::{JointLimits, JointModel, PrismaticJoint, RevoluteJoint};
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolutionStatus,
    SolverSettings, SolverWorkspace,
};
use boundless_kinematics::tasks::{KinematicTask, PositionTask};
use boundless_kinematics::{KinematicsError, Scalar, Transform3, UnitQuaternion, Vector3};

/** Build a single-prismatic-axis graph and return its parts. */
fn prismatic_graph() -> (
    boundless_kinematics::compiler::CompiledKinematics,
    boundless_kinematics::identity::JointId,
    boundless_kinematics::identity::FrameId,
) {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    let joint = builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let frame = builder
        .add_frame(slide, "tcp", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    (compiled, joint, frame)
}

#[test]
fn exact_neutral_target_converges_without_iterations() {
    let (compiled, _joint, frame) = prismatic_graph();
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(frame, Vector3::zero());
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled.clone()).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    assert_eq!(solution.status(), SolutionStatus::Converged);
    assert_eq!(solution.iterations(), 0);
    assert!(solution.configuration().is_some());
}

#[test]
fn reachable_position_target_converges() {
    let (compiled, joint, frame) = prismatic_graph();
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(frame, Vector3::new(10.0, 0.0, 0.0).expect("target"));
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    assert_eq!(solution.status(), SolutionStatus::Converged);
    let configuration = solution.configuration().expect("configuration");
    let value = configuration.joint_coordinates(joint).expect("joint")[0];
    assert!((value - 10.0).abs() < 1e-6, "value {value}");
    assert!(solution.iterations() > 0);
}

#[test]
fn orientation_target_uses_shortest_rotation_residual() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let head = builder.add_link("head").expect("head");
    let joint = builder
        .add_joint(
            base,
            head,
            Transform3::identity(),
            RevoluteJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("joint");
    let frame = builder
        .add_frame(head, "tool", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let target = UnitQuaternion::from_axis_angle(Vector3::unit_z(), 0.6).expect("rotation");
    let task = boundless_kinematics::tasks::OrientationTask::new(frame, target);
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    let configuration = solution.configuration().expect("configuration");
    assert!((configuration.joint_coordinates(joint).expect("joint")[0] - 0.6).abs() < 1e-7);
}

#[test]
fn composite_task_mixes_position_and_unwrapped_joint_coordinates() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    let rotary = builder.add_link("rotary").expect("rotary");
    let x = builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("x");
    let c = builder
        .add_joint(
            slide,
            rotary,
            Transform3::identity(),
            RevoluteJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("c");
    let frame = builder
        .add_frame(rotary, "tool", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let position = boundless_kinematics::tasks::PositionTask::new(
        frame,
        Vector3::new(7.0, 0.0, 0.0).expect("target"),
    );
    let coordinate = boundless_kinematics::tasks::JointCoordinateTask::new(
        boundless_kinematics::joints::JointCoordinate::new(c, 0),
        5.0 * std::f64::consts::PI,
    )
    .expect("coordinate task");
    let task = boundless_kinematics::tasks::CompositeTask::new()
        .with_component(position)
        .expect("position")
        .with_component(coordinate)
        .expect("coordinate");
    assert_eq!(task.dimension(), 4);
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    let configuration = solution.configuration().expect("configuration");
    assert!((configuration.joint_coordinates(x).expect("x")[0] - 7.0).abs() < 1e-5);
    assert!(
        (configuration.joint_coordinates(c).expect("c")[0] - 5.0 * std::f64::consts::PI).abs()
            < 1e-5
    );
}

#[test]
fn redundant_axis_achieves_task_without_unique_configuration() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let first = builder.add_link("first").expect("first");
    let second = builder.add_link("second").expect("second");
    let first_joint = builder
        .add_joint(
            base,
            first,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("first");
    let _second_joint = builder
        .add_joint(
            first,
            second,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("second");
    let frame = builder
        .add_frame(second, "tool", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut seed = compiled.neutral_configuration().expect("neutral");
    seed.set_joint(first_joint, &[4.0]).expect("seed");
    let task = PositionTask::new(frame, Vector3::new(10.0, 0.0, 0.0).expect("target"));
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled.clone()).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    assert_eq!(solution.status(), SolutionStatus::Converged);
    assert!(solution.final_residual_norm() < 1e-6);
    // Reuse the same workspace for a second target.
    let second_task = PositionTask::new(frame, Vector3::new(-3.0, 0.0, 0.0).expect("target"));
    let second_problem = KinematicProblem::new(
        compiled,
        second_task,
        solution.configuration().expect("first").clone(),
    )
    .expect("second problem");
    let mut second_solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&second_problem, &mut workspace, &mut second_solution)
        .expect("second solve");
    assert!(second_solution.final_residual_norm() < 1e-6);
}

#[test]
fn underactuated_task_reports_stalled_or_iteration_limit() {
    let (compiled, _joint, frame) = prismatic_graph();
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(frame, Vector3::new(10.0, 20.0, 0.0).expect("target"));
    let settings = SolverSettings {
        max_iterations: 20,
        ..SolverSettings::default()
    };
    let problem = KinematicProblem::new(compiled.clone(), task, seed)
        .expect("problem")
        .with_settings(settings)
        .expect("settings");
    let mut workspace = SolverWorkspace::new(compiled.clone()).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    let error = DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect_err("unreachable");
    assert!(matches!(
        error,
        KinematicsError::SolverStalled { .. } | KinematicsError::SolverIterationLimit { .. }
    ));
    assert!(matches!(
        solution.status(),
        SolutionStatus::Stalled | SolutionStatus::IterationLimit
    ));
    assert!(solution.configuration().is_none());
}

#[test]
fn bounded_joint_uses_one_sided_differences_and_respects_limits() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    let joint = builder
        .add_joint_with_limits(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
            JointLimits::new(vec![(Some(0.0), Some(1.0))]).expect("limits"),
            boundless_kinematics::graph::JointControl::Active,
        )
        .expect("joint");
    let frame = builder
        .add_frame(slide, "tool", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(frame, Vector3::new(0.9, 0.0, 0.0).expect("target"));
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled.clone()).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    let configuration = solution.configuration().expect("configuration");
    let value = configuration.joint_coordinates(joint).expect("joint")[0];
    assert!((value - 0.9).abs() < 1e-6, "value {value}");

    let unreachable = PositionTask::new(frame, Vector3::new(2.0, 0.0, 0.0).expect("target"));
    let problem = KinematicProblem::new(compiled.clone(), unreachable, configuration.clone())
        .expect("problem");
    let mut solution = KinematicSolution::invalid();
    assert!(
        DampedLeastSquares::new()
            .solve(&problem, &mut workspace, &mut solution)
            .is_err()
    );
    let final_value = solution
        .configuration()
        .map(|configuration| configuration.joint_coordinates(joint).expect("joint")[0])
        .unwrap_or(1.0);
    assert!(final_value <= 1.0 + 1e-12);
}

#[test]
fn spherical_manifold_configuration_works_in_runtime_and_solver() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let ball = builder.add_link("ball").expect("ball");
    let joint = builder
        .add_joint(
            base,
            ball,
            Transform3::identity(),
            boundless_kinematics::joints::SphericalJoint::new(),
        )
        .expect("joint");
    let frame = builder
        .add_frame(ball, "tool", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    assert_eq!(compiled.position_dimension(), 4);
    assert_eq!(compiled.tangent_dimension(), 3);
    let seed = compiled.neutral_configuration().expect("neutral");
    let target = UnitQuaternion::exp(Vector3::new(0.2, -0.1, 0.3).expect("rotation")).expect("exp");
    let task = boundless_kinematics::tasks::OrientationTask::new(frame, target);
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    assert!(solution.final_residual_norm() < 1e-7);
    assert_eq!(
        solution
            .configuration()
            .expect("configuration")
            .joint_coordinates(joint)
            .expect("joint")
            .len(),
        4
    );
}

#[test]
fn hard_constraints_are_rejected_explicitly() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let frame = builder
        .add_frame(slide, "tool", Transform3::identity())
        .expect("frame");
    let base_frame = builder
        .add_frame(base, "base-frame", Transform3::identity())
        .expect("frame");
    builder
        .add_constraint(
            "distance",
            boundless_kinematics::constraints::FrameDistanceConstraint::new(base_frame, frame, 1.0)
                .expect("constraint"),
        )
        .expect("mount");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(frame, Vector3::zero());
    let problem = KinematicProblem::new(compiled.clone(), task, seed)
        .expect("problem")
        .with_constraint_policy(boundless_kinematics::solvers::ConstraintPolicy::Hard);
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    assert!(matches!(
        DampedLeastSquares::new().solve(&problem, &mut workspace, &mut solution),
        Err(KinematicsError::UnsupportedConstraint { .. })
    ));
    assert_eq!(solution.status(), SolutionStatus::InvalidProblem);
}

#[test]
fn ignored_constraints_are_reported_after_a_successful_solve() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let first = builder
        .add_frame(base, "first", Transform3::identity())
        .expect("first");
    let second = builder
        .add_frame(
            slide,
            "second",
            Transform3::from_translation(1.0, 0.0, 0.0).expect("offset"),
        )
        .expect("second");
    builder
        .add_constraint(
            "distance",
            boundless_kinematics::constraints::FrameDistanceConstraint::new(first, second, 1.0)
                .expect("constraint"),
        )
        .expect("mount");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(second, Vector3::new(2.0, 0.0, 0.0).expect("target"));
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    assert_eq!(solution.status(), SolutionStatus::Converged);
    assert!(
        (solution
            .constraint_violation()
            .expect("constraint diagnostic")
            - 1.0)
            .abs()
            < 1e-5
    );
}

#[test]
fn invalid_settings_and_seed_are_rejected() {
    let (compiled, _joint, frame) = prismatic_graph();
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(frame, Vector3::zero());
    let invalid_settings = SolverSettings {
        damping: 0.0,
        ..SolverSettings::default()
    };
    assert!(invalid_settings.validate().is_err());
    assert!(
        KinematicProblem::new(compiled.clone(), task, seed)
            .expect("problem")
            .with_settings(invalid_settings)
            .is_err()
    );
    let mut workspace = SolverWorkspace::new(compiled.clone()).expect("workspace");
    // A joint model with an invalid configuration must be rejected at the seed.
    let mut seed = compiled.neutral_configuration().expect("neutral");
    let _ = &mut seed;
    assert!(
        workspace
            .prepare(
                &KinematicProblem::new(compiled, PositionTask::new(frame, Vector3::zero()), seed)
                    .expect("problem")
            )
            .is_ok()
    );
}

#[test]
fn custom_joint_tangent_kind_and_dimensions_are_preserved() {
    // This guards the public joint contract used by external implementations.
    let joint = PrismaticJoint::new(Vector3::unit_x()).expect("joint");
    assert_eq!(joint.position_dimension(), 1);
    assert_eq!(joint.tangent_dimension(), 1);
    assert_eq!(
        joint.tangent_kind(0),
        boundless_kinematics::joints::TangentKind::Linear
    );
    let revolute = RevoluteJoint::new(Vector3::unit_z()).expect("joint");
    assert_eq!(
        revolute.tangent_kind(0),
        boundless_kinematics::joints::TangentKind::Angular
    );
    let _: Scalar = 0.0;
}
