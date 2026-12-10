use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::joints::{
    JointCoordinate, PrismaticJoint, RevoluteJoint, SphericalJoint,
};
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolverWorkspace,
};
use boundless_kinematics::tasks::{
    JointCoordinateTask, KinematicTask, PoseTask, RelativeOrientationTask, RelativePoseTask,
};
use boundless_kinematics::{Scalar, Transform3, UnitQuaternion, Vector3};

/** Build a two-axis planar fixture used by pose tasks. */
fn planar_fixture() -> (
    boundless_kinematics::compiler::CompiledKinematics,
    boundless_kinematics::identity::JointId,
    boundless_kinematics::identity::JointId,
    boundless_kinematics::identity::FrameId,
    boundless_kinematics::identity::FrameId,
) {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let carriage = builder.add_link("carriage").expect("carriage");
    let turret = builder.add_link("turret").expect("turret");
    let x = builder
        .add_joint(
            base,
            carriage,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("x");
    let c = builder
        .add_joint(
            carriage,
            turret,
            Transform3::identity(),
            RevoluteJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("c");
    let base_frame = builder
        .add_frame(base, "base-frame", Transform3::identity())
        .expect("base frame");
    let tool = builder
        .add_frame(turret, "tool", Transform3::identity())
        .expect("tool");
    (
        builder.build().expect("graph").compile().expect("compile"),
        x,
        c,
        base_frame,
        tool,
    )
}

#[test]
fn absolute_pose_task_solves_position_and_orientation() {
    let (compiled, x, c, _base_frame, tool) = planar_fixture();
    let seed = compiled.neutral_configuration().expect("neutral");
    let target = Transform3::from_parts(
        UnitQuaternion::from_axis_angle(Vector3::unit_z(), 0.4).expect("rotation"),
        Vector3::new(3.0, 0.0, 0.0).expect("translation"),
    );
    let task = PoseTask::new(tool, target);
    assert_eq!(task.dimension(), 6);
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    let configuration = solution.configuration().expect("configuration");
    assert!((configuration.joint_coordinates(x).expect("x")[0] - 3.0).abs() < 1e-5);
    assert!((configuration.joint_coordinates(c).expect("c")[0] - 0.4).abs() < 1e-6);
}

#[test]
fn relative_pose_and_orientation_tasks_use_moving_frames() {
    let (compiled, x, c, base_frame, tool) = planar_fixture();
    let target = Transform3::from_parts(
        UnitQuaternion::from_axis_angle(Vector3::unit_z(), -0.3).expect("rotation"),
        Vector3::new(2.0, 0.0, 0.0).expect("translation"),
    );
    let task = RelativePoseTask::new(base_frame, tool, target);
    let seed = compiled.neutral_configuration().expect("neutral");
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled.clone()).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    let configuration = solution.configuration().expect("configuration");
    assert!((configuration.joint_coordinates(x).expect("x")[0] - 2.0).abs() < 1e-5);
    assert!((configuration.joint_coordinates(c).expect("c")[0] + 0.3).abs() < 1e-6);

    let orientation = RelativeOrientationTask::new(
        base_frame,
        tool,
        UnitQuaternion::from_axis_angle(Vector3::unit_z(), 0.25).expect("rotation"),
    );
    let problem = KinematicProblem::new(
        compiled.clone(),
        orientation,
        compiled.neutral_configuration().expect("neutral"),
    )
    .expect("orientation problem");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("orientation solve");
    assert!(
        (solution
            .configuration()
            .expect("configuration")
            .joint_coordinates(c)
            .expect("c")[0]
            - 0.25)
            .abs()
            < 1e-7
    );
}

#[test]
fn joint_coordinate_task_rejects_manifold_component_selection() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let ball = builder.add_link("ball").expect("ball");
    let joint = builder
        .add_joint(base, ball, Transform3::identity(), SphericalJoint::new())
        .expect("joint");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let task = JointCoordinateTask::new(JointCoordinate::new(joint, 0), 0.0).expect("task");
    assert!(task.validate(&compiled).is_err());
}

#[test]
fn passive_joints_are_excluded_from_default_active_coordinates() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let active = builder.add_link("active").expect("active");
    let passive = builder.add_link("passive").expect("passive");
    let active_joint = builder
        .add_joint(
            base,
            active,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("active");
    builder
        .add_joint_with_limits(
            base,
            passive,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_y()).expect("joint"),
            boundless_kinematics::joints::JointLimits::unbounded(1),
            boundless_kinematics::graph::JointControl::Passive,
        )
        .expect("passive");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let active = compiled.active_tangent_indices();
    assert_eq!(active.len(), 1);
    assert_eq!(
        active[0],
        compiled
            .joint(active_joint)
            .expect("joint")
            .tangent_range()
            .start
    );
    let _: Scalar = 0.0;
}
