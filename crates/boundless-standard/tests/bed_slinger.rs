use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolverWorkspace,
};
use boundless_kinematics::{Scalar, Tolerance, Transform3, Vector3};
use boundless_standard::kinematics::BedSlinger;

/** Return a tight comparison tolerance. */
fn tight() -> Tolerance {
    Tolerance::new(1e-9, 1e-9).expect("tolerance")
}

/** Require a vector to match independent reference values. */
fn assert_vector(actual: Vector3, expected: [Scalar; 3]) {
    let expected = Vector3::from_array(expected).expect("reference");
    assert!(
        actual.approximately_equals(&expected, tight()),
        "unexpected vector {actual:?}"
    );
}

/** Build a runtime and evaluate a supplied XYZ configuration. */
fn evaluate(
    model: &BedSlinger,
    x: Scalar,
    y: Scalar,
    z: Scalar,
) -> (
    boundless_kinematics::runtime::KinematicRuntime,
    boundless_kinematics::compiler::CompiledKinematics,
) {
    let compiled = model.compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration.set_joint(model.joints().x, &[x]).expect("x");
    configuration.set_joint(model.joints().y, &[y]).expect("y");
    configuration.set_joint(model.joints().z, &[z]).expect("z");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    (runtime, compiled)
}

#[test]
fn bed_slinger_relative_position_acceptance() {
    let model = BedSlinger::builder().build().expect("model");
    let (runtime, _) = evaluate(&model, 100.0, -80.0, 20.0);
    assert_vector(
        runtime
            .relative_transform(model.frames().build_plate, model.frames().nozzle_tcp)
            .expect("relative")
            .translation(),
        [100.0, 80.0, 20.0],
    );
}

#[test]
fn bed_slinger_world_and_relative_positions() {
    let model = BedSlinger::builder().build().expect("model");
    let (runtime, _) = evaluate(&model, 100.0, 30.0, 20.0);
    assert_vector(
        runtime
            .frame_transform(model.frames().nozzle_tcp)
            .expect("nozzle")
            .translation(),
        [100.0, 0.0, 20.0],
    );
    assert_vector(
        runtime
            .frame_transform(model.frames().build_plate)
            .expect("bed")
            .translation(),
        [0.0, 30.0, 0.0],
    );
    assert_vector(
        runtime
            .relative_transform(model.frames().build_plate, model.frames().nozzle_tcp)
            .expect("relative")
            .translation(),
        [100.0, -30.0, 20.0],
    );
}

#[test]
fn bed_slinger_inverse_position_target() {
    let model = BedSlinger::builder().build().expect("model");
    let compiled = model.compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = model.position_task(Vector3::new(50.0, 80.0, 10.0).expect("target"));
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
            - 50.0)
            .abs()
            < 1e-6
    );
    assert!(
        (configuration
            .joint_coordinates(model.joints().y)
            .expect("y")[0]
            + 80.0)
            .abs()
            < 1e-6
    );
    assert!(
        (configuration
            .joint_coordinates(model.joints().z)
            .expect("z")[0]
            - 10.0)
            .abs()
            < 1e-6
    );
}

#[test]
fn bed_slinger_jacobian_matches_independent_reference() {
    let model = BedSlinger::builder().build().expect("model");
    let compiled = model.compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration
        .set_joint(model.joints().x, &[100.0])
        .expect("x");
    configuration
        .set_joint(model.joints().y, &[30.0])
        .expect("y");
    configuration
        .set_joint(model.joints().z, &[20.0])
        .expect("z");
    let task = model.position_task(Vector3::zero());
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
    let active = vec![x, y, z];
    let mut jacobian_workspace =
        boundless_kinematics::jacobian::JacobianWorkspace::new(compiled.clone(), 3)
            .expect("jacobian workspace");
    let mut jacobian = boundless_kinematics::DenseMatrix::zeros(3, 3).expect("jacobian matrix");
    boundless_kinematics::jacobian::numerical_jacobian(
        &compiled,
        &task,
        &configuration,
        &active,
        boundless_kinematics::jacobian::FiniteDifferenceSteps::defaults(),
        &mut jacobian_workspace,
        &mut jacobian,
    )
    .expect("jacobian");
    let expected = [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]];
    for (row, expected_row) in expected.iter().enumerate() {
        for (column, &expected_value) in expected_row.iter().enumerate() {
            let value = jacobian.value(row, column).expect("entry");
            assert!(
                (value - expected_value).abs() < 1e-5,
                "row {row} column {column}: {value}"
            );
        }
    }
}

#[test]
fn bed_slinger_inverted_y_direction_emerges_from_geometry() {
    let model = BedSlinger::builder()
        .with_axis_directions(
            Vector3::unit_x(),
            Vector3::new(0.0, -1.0, 0.0).expect("direction"),
            Vector3::unit_z(),
        )
        .build()
        .expect("model");
    let (runtime, _) = evaluate(&model, 10.0, 30.0, -5.0);
    assert_vector(
        runtime
            .relative_transform(model.frames().build_plate, model.frames().nozzle_tcp)
            .expect("relative")
            .translation(),
        [10.0, 30.0, -5.0],
    );
}

#[test]
fn bed_slinger_nonzero_frame_offsets_match_reference() {
    let model = BedSlinger::builder()
        .with_nozzle_placement(Transform3::from_translation(1.0, 2.0, 3.0).expect("nozzle"))
        .with_build_plate_placement(Transform3::from_translation(4.0, 5.0, 6.0).expect("bed"))
        .build()
        .expect("model");
    let (runtime, _) = evaluate(&model, 10.0, 20.0, 30.0);
    assert_vector(
        runtime
            .frame_transform(model.frames().nozzle_tcp)
            .expect("nozzle")
            .translation(),
        [11.0, 2.0, 33.0],
    );
    assert_vector(
        runtime
            .frame_transform(model.frames().build_plate)
            .expect("bed")
            .translation(),
        [4.0, 25.0, 6.0],
    );
    assert_vector(
        runtime
            .relative_transform(model.frames().build_plate, model.frames().nozzle_tcp)
            .expect("relative")
            .translation(),
        [7.0, -23.0, 27.0],
    );
}
