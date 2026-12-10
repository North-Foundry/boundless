use boundless_math::{
    DenseMatrix, MathError, Scalar, Tolerance, Transform3, UnitQuaternion, Vector3,
};

/** Return a tight tolerance for independent reference comparisons. */
fn tight() -> Tolerance {
    Tolerance::new(1e-12, 1e-12).expect("valid tolerance")
}

/** Require a vector to match independently calculated components. */
fn assert_vector(vector: Vector3, expected: [Scalar; 3]) {
    let expected = Vector3::from_array(expected).expect("finite reference");
    assert!(
        vector.approximately_equals(&expected, tight()),
        "unexpected vector: {vector:?}"
    );
}

/** Build a rotation around the positive Z axis. */
fn rotation_z(angle: Scalar) -> UnitQuaternion {
    UnitQuaternion::from_axis_angle(Vector3::unit_z(), angle).expect("valid rotation")
}

#[test]
fn z_rotation_maps_positive_x_to_positive_y() {
    let x = Vector3::unit_x();
    assert_vector(
        rotation_z(std::f64::consts::FRAC_PI_2)
            .rotate_vector(&x)
            .expect("finite rotation"),
        [0.0, 1.0, 0.0],
    );
    assert_vector(
        rotation_z(-std::f64::consts::FRAC_PI_2)
            .rotate_vector(&x)
            .expect("finite rotation"),
        [0.0, -1.0, 0.0],
    );
}

#[test]
fn transformation_composition_matches_reference() {
    let translate_one = Transform3::from_translation(10.0, 0.0, 0.0).expect("translation");
    let rotate = Transform3::from_rotation(rotation_z(std::f64::consts::FRAC_PI_2));
    let translate_three = Transform3::from_translation(5.0, 0.0, 0.0).expect("translation");
    let composed = translate_one
        .compose(&rotate)
        .expect("composition")
        .compose(&translate_three)
        .expect("composition");
    assert_vector(composed.translation(), [10.0, 5.0, 0.0]);
    assert!(
        composed
            .rotation()
            .approximately_equals(&rotation_z(std::f64::consts::FRAC_PI_2), 1e-12)
    );
}

#[test]
fn transformation_and_inverse_compose_to_identity() {
    let transform = Transform3::from_parts(
        UnitQuaternion::from_axis_angle(Vector3::new(1.0, 2.0, 3.0).expect("axis"), 0.83)
            .expect("rotation"),
        Vector3::new(4.0, -7.0, 2.5).expect("translation"),
    );
    let identity = transform
        .compose(&transform.inverse().expect("inverse"))
        .expect("composition");
    assert!(identity.approximately_equals(
        &Transform3::identity(),
        Tolerance::new(1e-12, 1e-12).expect("tolerance"),
        1e-12
    ));
}

#[test]
fn translation_and_rotation_do_not_commute() {
    let translation = Transform3::from_translation(1.0, 0.0, 0.0).expect("translation");
    let rotation = Transform3::from_rotation(rotation_z(std::f64::consts::FRAC_PI_2));
    let translation_then_rotation = translation.compose(&rotation).expect("composition");
    let rotation_then_translation = rotation.compose(&translation).expect("composition");
    assert_vector(translation_then_rotation.translation(), [1.0, 0.0, 0.0]);
    assert_vector(rotation_then_translation.translation(), [0.0, 1.0, 0.0]);
}

#[test]
fn directions_transform_without_translation() {
    let transform = Transform3::from_parts(
        rotation_z(std::f64::consts::FRAC_PI_2),
        Vector3::new(100.0, 0.0, 0.0).expect("translation"),
    );
    assert_vector(
        transform
            .transform_direction(Vector3::unit_x())
            .expect("direction"),
        [0.0, 1.0, 0.0],
    );
    assert_vector(
        transform.transform_point(Vector3::unit_x()).expect("point"),
        [100.0, 1.0, 0.0],
    );
}

#[test]
fn quaternion_exp_and_log_are_inverse_maps() {
    for angle in [1e-14, 1e-8, 0.3, 2.0, std::f64::consts::PI - 1e-6] {
        let vector = Vector3::new(0.0, 0.0, angle).expect("rotation vector");
        let rotation = UnitQuaternion::exp(vector).expect("exponential");
        let recovered = rotation.log().expect("logarithm");
        let expected = Vector3::from_array([0.0, 0.0, angle]).expect("reference");
        assert!(
            recovered
                .approximately_equals(&expected, Tolerance::new(1e-10, 1e-10).expect("tolerance")),
            "angle {angle}: recovered {recovered:?}"
        );
    }
}

#[test]
fn quaternion_log_uses_shortest_rotation_and_sign_equivalence() {
    let rotation = rotation_z(0.4);
    let negated = UnitQuaternion::from_components([
        -rotation.w(),
        -rotation.x(),
        -rotation.y(),
        -rotation.z(),
    ])
    .expect("negated unit quaternion");
    assert!(rotation.approximately_equals(&negated, 1e-12));
    let log = rotation.log().expect("logarithm");
    assert!((log.z() - 0.4).abs() < 1e-12);
    assert!(log.norm().expect("norm") <= std::f64::consts::PI);
}

#[test]
fn quaternion_rotation_matches_rotation_matrix() {
    let rotation =
        UnitQuaternion::from_axis_angle(Vector3::new(1.0, -2.0, 0.5).expect("axis"), 1.1)
            .expect("rotation");
    let vector = Vector3::new(3.0, -4.0, 2.0).expect("vector");
    let quaternion_result = rotation.rotate_vector(&vector).expect("rotation");
    let matrix_result = rotation
        .to_matrix3()
        .multiply_vector(&vector)
        .expect("matrix rotation");
    assert!(
        quaternion_result.approximately_equals(&matrix_result, tight()),
        "{quaternion_result:?} != {matrix_result:?}"
    );
}

#[test]
fn invalid_quaternions_and_axes_are_rejected() {
    assert_eq!(
        UnitQuaternion::new(0.0, 0.0, 0.0, 0.0),
        Err(MathError::InvalidQuaternion)
    );
    assert_eq!(
        UnitQuaternion::new(f64::NAN, 0.0, 0.0, 0.0),
        Err(MathError::NonFiniteInput)
    );
    assert_eq!(
        UnitQuaternion::from_unit_components([0.5, 0.0, 0.0, 0.0]),
        Err(MathError::InvalidQuaternion)
    );
    assert_eq!(
        UnitQuaternion::from_axis_angle(Vector3::zero(), 1.0),
        Err(MathError::ZeroNorm)
    );
}

#[test]
fn vector_normalization_rejects_zero_and_handles_extremes() {
    assert_eq!(Vector3::zero().normalized(), Err(MathError::ZeroNorm));
    let tiny = Vector3::new(1e-200, 0.0, 0.0).expect("tiny vector");
    assert_vector(tiny.normalized().expect("normalization"), [1.0, 0.0, 0.0]);
    let huge = Vector3::new(1e300, 1e300, 0.0).expect("large vector");
    let normalized = huge.normalized().expect("normalization");
    assert!((normalized.norm().expect("norm") - 1.0).abs() < 1e-12);
}

#[test]
fn dense_matrix_multiplication_and_transpose() {
    let left = DenseMatrix::new(2, 3, vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]).expect("matrix");
    let right = DenseMatrix::new(3, 2, vec![7.0, 8.0, 9.0, 10.0, 11.0, 12.0]).expect("matrix");
    let product = left.multiply(&right).expect("product");
    assert_eq!(product.values(), &[58.0, 64.0, 139.0, 154.0]);
    let transpose = left.transpose().expect("transpose");
    assert_eq!(transpose.value(2, 1), Some(6.0));
}

#[test]
fn dense_linear_solvers_recover_reference_solutions() {
    let symmetric = DenseMatrix::new(2, 2, vec![4.0, 1.0, 1.0, 3.0]).expect("matrix");
    let solution = symmetric.cholesky_solve(&[1.0, 2.0]).expect("solve");
    let tolerance = Tolerance::new(1e-12, 1e-12).expect("tolerance");
    assert!(tolerance.matches(solution[0], 1.0 / 11.0));
    assert!(tolerance.matches(solution[1], 7.0 / 11.0));

    let nonsymmetric = DenseMatrix::new(2, 2, vec![0.0, 2.0, 1.0, 3.0]).expect("matrix");
    let solution = nonsymmetric.lu_solve(&[4.0, 5.0]).expect("solve");
    assert!(tolerance.matches(solution[0], -1.0));
    assert!(tolerance.matches(solution[1], 2.0));
}

#[test]
fn invalid_dense_matrix_inputs_are_rejected() {
    assert_eq!(
        DenseMatrix::new(2, 2, vec![1.0, 2.0, 3.0]),
        Err(MathError::InvalidMatrixShape)
    );
    assert_eq!(
        DenseMatrix::new(0, 2, Vec::<Scalar>::new()),
        Err(MathError::InvalidMatrixShape)
    );
    assert_eq!(
        DenseMatrix::new(1, 2, vec![1.0, f64::INFINITY]),
        Err(MathError::NonFiniteInput)
    );
    let not_positive = DenseMatrix::new(2, 2, vec![1.0, 2.0, 2.0, 1.0]).expect("matrix");
    assert_eq!(
        not_positive.cholesky_solve(&[1.0, 1.0]),
        Err(MathError::NotPositiveDefinite)
    );
    let singular = DenseMatrix::new(2, 2, vec![1.0, 2.0, 2.0, 4.0]).expect("matrix");
    assert_eq!(
        singular.lu_solve(&[1.0, 1.0]),
        Err(MathError::SingularMatrix)
    );
}
