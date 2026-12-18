use boundless_kinematics::joints::JointLimits;
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolverWorkspace,
};
use boundless_kinematics::{Scalar, Tolerance, Transform3, Vector3};
use boundless_standard::kinematics::CartesianXYZCHead;

/** Return a tight comparison tolerance. */
fn tight() -> Tolerance {
    Tolerance::new(1e-8, 1e-8).expect("tolerance")
}

/** Require a position vector to match independent reference values. */
fn assert_vector(actual: Vector3, expected: [Scalar; 3]) {
    let expected = Vector3::from_array(expected).expect("reference");
    assert!(
        actual.approximately_equals(&expected, tight()),
        "unexpected vector {actual:?}"
    );
}

/** Configure XYZC on a compiled model. */
fn configuration(
    model: &CartesianXYZCHead,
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
fn rotary_head_zero_offset_relative_position() {
    let model = CartesianXYZCHead::builder().build().expect("model");
    let compiled = model.compile().expect("compile");
    let configuration = configuration(&model, 100.0, 200.0, 50.0, std::f64::consts::FRAC_PI_2);
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_vector(
        runtime
            .relative_transform(model.frames().workpiece, model.frames().tool_tcp)
            .expect("relative")
            .translation(),
        [100.0, 200.0, 50.0],
    );
    assert!(
        (configuration
            .joint_coordinates(model.joints().c)
            .expect("c")[0]
            - std::f64::consts::FRAC_PI_2)
            .abs()
            < 1e-12
    );
}

#[test]
fn rotary_head_eccentric_tool_rotates_clockwise() {
    let model = CartesianXYZCHead::builder()
        .with_tool_placement(Transform3::from_translation(10.0, 0.0, 0.0).expect("tool"))
        .build()
        .expect("model");
    let compiled = model.compile().expect("compile");
    let configuration = configuration(&model, 100.0, 200.0, 50.0, std::f64::consts::FRAC_PI_2);
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_vector(
        runtime
            .frame_transform(model.frames().tool_tcp)
            .expect("tcp")
            .translation(),
        [100.0, 190.0, 50.0],
    );
}

#[test]
fn rotary_head_inverse_discovers_eccentricity_compensation() {
    let model = CartesianXYZCHead::builder()
        .with_tool_placement(Transform3::from_translation(10.0, 0.0, 0.0).expect("tool"))
        .build()
        .expect("model");
    let compiled = model.compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = model
        .task(
            Vector3::new(100.0, 200.0, 50.0).expect("target"),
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
            - 100.0)
            .abs()
            < 1e-5
    );
    assert!(
        (configuration
            .joint_coordinates(model.joints().y)
            .expect("y")[0]
            - 210.0)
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
fn rotary_head_multigiro_preserves_coordinate_and_orientation() {
    let model = CartesianXYZCHead::builder()
        .with_tool_placement(Transform3::from_translation(10.0, 0.0, 0.0).expect("tool"))
        .build()
        .expect("model");
    let compiled = model.compile().expect("compile");
    let quarter = configuration(&model, 100.0, 200.0, 50.0, std::f64::consts::FRAC_PI_2);
    let five_quarter = configuration(
        &model,
        100.0,
        200.0,
        50.0,
        5.0 * std::f64::consts::FRAC_PI_2,
    );
    assert_ne!(
        quarter.coordinates(),
        five_quarter.coordinates(),
        "stored coordinates must remain unwrapped"
    );
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&quarter).expect("quarter");
    let quarter_rotation = runtime
        .frame_transform(model.frames().tool_tcp)
        .expect("tcp")
        .rotation();
    runtime.evaluate(&five_quarter).expect("five quarter");
    let five_quarter_rotation = runtime
        .frame_transform(model.frames().tool_tcp)
        .expect("tcp")
        .rotation();
    assert!(quarter_rotation.approximately_equals(&five_quarter_rotation, 1e-12));
}

#[test]
fn rotary_head_counterclockwise_sense_rotates_offset_toward_positive_y() {
    let model = CartesianXYZCHead::builder()
        .with_tool_placement(Transform3::from_translation(10.0, 0.0, 0.0).expect("tool"))
        .with_clockwise_positive_c(false)
        .build()
        .expect("model");
    let compiled = model.compile().expect("compile");
    let configuration = configuration(&model, 100.0, 200.0, 50.0, std::f64::consts::FRAC_PI_2);
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_vector(
        runtime
            .frame_transform(model.frames().tool_tcp)
            .expect("tcp")
            .translation(),
        [100.0, 210.0, 50.0],
    );
}

#[test]
fn rotary_head_nonzero_workpiece_and_tool_placements() {
    let model = CartesianXYZCHead::builder()
        .with_tool_placement(Transform3::from_translation(10.0, 0.0, 0.0).expect("tool"))
        .with_workpiece_placement(Transform3::from_translation(5.0, -3.0, 2.0).expect("workpiece"))
        .build()
        .expect("model");
    let compiled = model.compile().expect("compile");
    let configuration = configuration(&model, 100.0, 200.0, 50.0, std::f64::consts::FRAC_PI_2);
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_vector(
        runtime
            .relative_transform(model.frames().workpiece, model.frames().tool_tcp)
            .expect("relative")
            .translation(),
        [95.0, 193.0, 48.0],
    );
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = model
        .task(
            Vector3::new(95.0, 203.0, 48.0).expect("target"),
            std::f64::consts::FRAC_PI_2,
        )
        .expect("task");
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new()
        .solve(&problem, &mut workspace, &mut solution)
        .expect("solve");
    let solved = solution.configuration().expect("configuration");
    assert!((solved.joint_coordinates(model.joints().x).expect("x")[0] - 100.0).abs() < 1e-5);
    assert!((solved.joint_coordinates(model.joints().y).expect("y")[0] - 210.0).abs() < 1e-5);
    assert!((solved.joint_coordinates(model.joints().z).expect("z")[0] - 50.0).abs() < 1e-5);
}

#[test]
fn rotary_head_bounded_and_continuous_operation() {
    let bounded = CartesianXYZCHead::builder()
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
    configuration
        .set_joint(bounded.joints().c, &[std::f64::consts::FRAC_PI_2])
        .expect("within limit");
    assert!(
        configuration
            .set_joint(bounded.joints().c, &[std::f64::consts::PI])
            .is_err(),
        "bounded C must reject an out-of-range coordinate"
    );

    let continuous = CartesianXYZCHead::builder().build().expect("model");
    let compiled = continuous.compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration
        .set_joint(continuous.joints().c, &[5.0 * std::f64::consts::FRAC_PI_2])
        .expect("continuous multigiro");
    assert_eq!(
        configuration
            .joint_coordinates(continuous.joints().c)
            .expect("c"),
        &[5.0 * std::f64::consts::FRAC_PI_2]
    );
}
