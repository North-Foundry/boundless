use boundless_kinematics::joints::JointLimits;
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolverWorkspace,
};
use boundless_kinematics::{Scalar, Tolerance, Transform3, Vector3};
use boundless_standard::kinematics::CartesianXYZCTable;

/** Return a tight comparison tolerance. */
fn tight() -> Tolerance {
    Tolerance::new(1e-8, 1e-8).expect("tolerance")
}

/** Require a vector to match independent reference values. */
fn assert_vector(actual: Vector3, expected: [Scalar; 3]) {
    let expected = Vector3::from_array(expected).expect("reference");
    assert!(
        actual.approximately_equals(&expected, tight()),
        "unexpected vector {actual:?}"
    );
}

/** Configure XYZC on a compiled table model. */
fn configuration(
    model: &CartesianXYZCTable,
    x: Scalar,
    y: Scalar,
    z: Scalar,
    c: Scalar,
) -> boundless_kinematics::runtime::KinematicConfiguration {
    let compiled = model.compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration.set_joint(model.joints().x, &[x]).expect("x");
    configuration.set_joint(model.joints().y, &[y]).expect("y");
    configuration.set_joint(model.joints().z, &[z]).expect("z");
    configuration.set_joint(model.joints().c, &[c]).expect("c");
    configuration
}

#[test]
fn rotary_table_world_and_relative_positions() {
    let model = CartesianXYZCTable::builder().build().expect("model");
    let compiled = model.compile().expect("compile");
    let configuration = configuration(&model, 100.0, 20.0, 50.0, std::f64::consts::FRAC_PI_2);
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_vector(
        runtime
            .frame_transform(model.frames().tool_tcp)
            .expect("tcp")
            .translation(),
        [100.0, 20.0, 50.0],
    );
    assert_vector(
        runtime
            .relative_transform(model.frames().workpiece, model.frames().tool_tcp)
            .expect("relative")
            .translation(),
        [-20.0, 100.0, 50.0],
    );
    assert!(
        runtime
            .frame_transform(model.frames().tool_tcp)
            .expect("tcp")
            .rotation()
            .approximately_equals(&boundless_kinematics::UnitQuaternion::identity(), 1e-12),
        "the tool orientation must remain unchanged"
    );
}

#[test]
fn rotary_table_inverse_target() {
    let model = CartesianXYZCTable::builder().build().expect("model");
    let compiled = model.compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = model
        .task(
            Vector3::new(100.0, 20.0, 50.0).expect("target"),
            std::f64::consts::FRAC_PI_2,
        )
        .expect("task");
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    let configuration = solution.configuration().expect("configuration");
    assert!(
        (configuration
            .joint_coordinates(model.joints().x)
            .expect("x")[0]
            - 20.0)
            .abs()
            < 1e-5
    );
    assert!(
        (configuration
            .joint_coordinates(model.joints().y)
            .expect("y")[0]
            + 100.0)
            .abs()
            < 1e-5
    );
    assert!(
        (configuration
            .joint_coordinates(model.joints().z)
            .expect("z")[0]
            - 50.0)
            .abs()
            < 1e-5
    );
    assert!(
        (configuration
            .joint_coordinates(model.joints().c)
            .expect("c")[0]
            - std::f64::consts::FRAC_PI_2)
            .abs()
            < 1e-5
    );
}

#[test]
fn rotary_table_eccentric_workpiece_rotates_with_table() {
    let model = CartesianXYZCTable::builder()
        .with_workpiece_placement(Transform3::from_translation(10.0, 0.0, 0.0).expect("workpiece"))
        .build()
        .expect("model");
    let compiled = model.compile().expect("compile");
    let configuration = configuration(&model, 0.0, 0.0, 0.0, std::f64::consts::FRAC_PI_2);
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_vector(
        runtime
            .frame_transform(model.frames().workpiece)
            .expect("workpiece")
            .translation(),
        [0.0, -10.0, 0.0],
    );
}

#[test]
fn rotary_table_rotation_moves_only_the_workpiece() {
    let model = CartesianXYZCTable::builder()
        .with_workpiece_placement(Transform3::from_translation(10.0, 0.0, 0.0).expect("workpiece"))
        .build()
        .expect("model");
    let compiled = model.compile().expect("compile");
    let zero = configuration(&model, 100.0, 20.0, 50.0, 0.0);
    let rotated = configuration(&model, 100.0, 20.0, 50.0, std::f64::consts::FRAC_PI_2);
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&zero).expect("zero");
    let zero_tcp = runtime
        .frame_transform(model.frames().tool_tcp)
        .expect("tcp");
    let zero_workpiece = runtime
        .frame_transform(model.frames().workpiece)
        .expect("workpiece");
    runtime.evaluate(&rotated).expect("rotated");
    let rotated_tcp = runtime
        .frame_transform(model.frames().tool_tcp)
        .expect("tcp");
    let rotated_workpiece = runtime
        .frame_transform(model.frames().workpiece)
        .expect("workpiece");
    assert_eq!(zero_tcp, rotated_tcp);
    assert!(!zero_workpiece.approximately_equals(
        &rotated_workpiece,
        Tolerance::new(1e-9, 1e-9).expect("tolerance"),
        1e-9
    ));
    assert!(
        !zero_workpiece
            .rotation()
            .approximately_equals(&rotated_workpiece.rotation(), 1e-9)
    );
}

#[test]
fn rotary_table_jacobian_captures_rotary_dependency() {
    let model = CartesianXYZCTable::builder().build().expect("model");
    let compiled = model.compile().expect("compile");
    let configuration = configuration(&model, 100.0, 20.0, 50.0, std::f64::consts::FRAC_PI_2);
    let task = model.task(Vector3::zero(), 0.0).expect("task");
    let x = compiled
        .joint(model.joints().x)
        .expect("x")
        .tangent_range()
        .start;
    let y = compiled
        .joint(model.joints().y)
        .expect("y")
        .tangent_range()
        .start;
    let z = compiled
        .joint(model.joints().z)
        .expect("z")
        .tangent_range()
        .start;
    let c = compiled
        .joint(model.joints().c)
        .expect("c")
        .tangent_range()
        .start;
    let active = vec![x, y, z, c];
    let mut workspace = boundless_kinematics::jacobian::JacobianWorkspace::new(compiled.clone(), 4)
        .expect("workspace");
    let mut jacobian = boundless_kinematics::DenseMatrix::zeros(4, 4).expect("matrix");
    boundless_kinematics::jacobian::numerical_jacobian(
        &compiled,
        &task,
        &configuration,
        &active,
        boundless_kinematics::jacobian::FiniteDifferenceSteps::defaults(),
        &mut workspace,
        &mut jacobian,
    )
    .expect("jacobian");
    // Position rows for Rz(+qC) * [qX, qY, qZ] at 90 degrees.
    let expected = [
        [0.0, -1.0, 0.0, -100.0],
        [1.0, 0.0, 0.0, -20.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    for (row, expected_row) in expected.iter().enumerate() {
        for (column, &expected_value) in expected_row.iter().enumerate() {
            let value = jacobian.value(row, column).expect("entry");
            assert!(
                (value - expected_value).abs() < 1e-4,
                "row {row} column {column}: {value}"
            );
        }
    }
}

#[test]
fn rotary_table_multigiro_and_limits() {
    let model = CartesianXYZCTable::builder().build().expect("model");
    let compiled = model.compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration
        .set_joint(model.joints().c, &[5.0 * std::f64::consts::FRAC_PI_2])
        .expect("multigiro");
    assert_eq!(
        configuration
            .joint_coordinates(model.joints().c)
            .expect("c"),
        &[5.0 * std::f64::consts::FRAC_PI_2]
    );
    let bounded = CartesianXYZCTable::builder()
        .with_c_limits(
            JointLimits::new(vec![(
                Some(-std::f64::consts::FRAC_PI_2),
                Some(std::f64::consts::FRAC_PI_2),
            )])
            .expect("limits"),
        )
        .build()
        .expect("model");
    let compiled = bounded.compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    assert!(
        configuration
            .set_joint(bounded.joints().c, &[std::f64::consts::PI])
            .is_err()
    );
}
