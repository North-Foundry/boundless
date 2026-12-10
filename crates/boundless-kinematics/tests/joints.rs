use boundless_kinematics::joints::{
    FixedJoint, FloatingJoint, HelicalJoint, JointModel, PlanarJoint, PrismaticJoint,
    RevoluteJoint, SphericalJoint, UniversalJoint,
};
use boundless_kinematics::{KinematicsError, Scalar, Transform3, UnitQuaternion, Vector3};

/**
 * Return the identity transform for direct joint evaluation.
 */
fn assert_translation(transform: Transform3, expected: [Scalar; 3]) {
    let expected = Vector3::from_array(expected).expect("finite reference");
    assert!(
        transform.translation().approximately_equals(
            &expected,
            boundless_kinematics::math::Tolerance::new(1e-12, 1e-12).expect("tolerance")
        ),
        "unexpected translation: {:?}",
        transform.translation()
    );
}

/**
 * Assert equality of two rotations through shortest angular distance.
 */
fn assert_rotation(left: UnitQuaternion, right: UnitQuaternion) {
    assert!(left.approximately_equals(&right, 1e-10));
}

#[test]
fn fixed_joint_uses_empty_coordinates() {
    let joint = FixedJoint;
    let mut neutral = [0.0; 0];
    joint.neutral(&mut neutral).expect("neutral");
    let transform = joint.transform(&[]).expect("transform");
    assert_eq!(transform, Transform3::identity());
    let mut difference = [0.0; 0];
    joint
        .difference(&[], &[], &mut difference)
        .expect("difference");
    assert_eq!(joint.position_dimension(), 0);
    assert_eq!(joint.tangent_dimension(), 0);
}

#[test]
fn prismatic_joint_evaluates_axis_translation() {
    let joint = PrismaticJoint::new(Vector3::new(2.0, 0.0, 0.0).expect("axis")).expect("joint");
    assert_eq!(joint.axis(), Vector3::unit_x());
    let transform = joint.transform(&[12.5]).expect("transform");
    assert_translation(transform, [12.5, 0.0, 0.0]);
    let mut next = [0.0; 1];
    joint
        .integrate(&[12.5], &[-2.5], &mut next)
        .expect("integrate");
    assert_eq!(next, [10.0]);
    let mut delta = [0.0; 1];
    joint
        .difference(&[10.0], &[-3.0], &mut delta)
        .expect("difference");
    assert_eq!(delta, [-13.0]);
}

#[test]
fn joints_reject_zero_axes_and_invalid_dimensions() {
    assert!(matches!(
        PrismaticJoint::new(Vector3::zero()),
        Err(KinematicsError::Math(
            boundless_kinematics::math::MathError::ZeroNorm
        ))
    ));
    assert!(matches!(
        RevoluteJoint::new(Vector3::zero()),
        Err(KinematicsError::Math(
            boundless_kinematics::math::MathError::ZeroNorm
        ))
    ));
    let joint = PrismaticJoint::new(Vector3::unit_x()).expect("joint");
    assert!(matches!(
        joint.transform(&[1.0, 2.0]),
        Err(KinematicsError::DimensionMismatch {
            expected: 1,
            actual: 2
        })
    ));
    assert!(matches!(
        joint.transform(&[f64::NAN]),
        Err(KinematicsError::InvalidConfiguration { .. })
    ));
}

#[test]
fn revolute_coordinates_remain_unwrapped() {
    let joint = RevoluteJoint::new(Vector3::unit_z()).expect("joint");
    let quarter = joint
        .transform(&[std::f64::consts::FRAC_PI_2])
        .expect("transform");
    let five_quarter = joint
        .transform(&[5.0 * std::f64::consts::FRAC_PI_2])
        .expect("transform");
    assert_rotation(quarter.rotation(), five_quarter.rotation());
    assert_ne!(
        std::f64::consts::FRAC_PI_2,
        5.0 * std::f64::consts::FRAC_PI_2
    );
    let mut next = [0.0; 1];
    joint
        .integrate(
            &[std::f64::consts::FRAC_PI_2],
            &[2.0 * std::f64::consts::PI],
            &mut next,
        )
        .expect("integrate");
    assert_eq!(next[0], 5.0 * std::f64::consts::FRAC_PI_2);
}

#[test]
fn helical_joint_couples_pitch_per_radian() {
    let joint = HelicalJoint::new(Vector3::unit_z(), 0.25).expect("joint");
    let transform = joint.transform(&[2.0]).expect("transform");
    assert_translation(transform, [0.0, 0.0, 0.5]);
    assert_rotation(
        transform.rotation(),
        UnitQuaternion::from_axis_angle(Vector3::unit_z(), 2.0).expect("rotation"),
    );
    assert_eq!(joint.pitch_per_radian(), 0.25);
}

#[test]
fn universal_joint_preserves_rotation_order() {
    let joint = UniversalJoint::new(Vector3::unit_x(), Vector3::unit_y()).expect("joint");
    let both = joint
        .transform(&[std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2])
        .expect("transform");
    let expected = UnitQuaternion::from_axis_angle(Vector3::unit_x(), std::f64::consts::FRAC_PI_2)
        .expect("first")
        .compose(
            &UnitQuaternion::from_axis_angle(Vector3::unit_y(), std::f64::consts::FRAC_PI_2)
                .expect("second"),
        )
        .expect("composition");
    assert_rotation(both.rotation(), expected);
    let swapped = UnitQuaternion::from_axis_angle(Vector3::unit_y(), std::f64::consts::FRAC_PI_2)
        .expect("first")
        .compose(
            &UnitQuaternion::from_axis_angle(Vector3::unit_x(), std::f64::consts::FRAC_PI_2)
                .expect("second"),
        )
        .expect("composition");
    assert!(!both.rotation().approximately_equals(&swapped, 1e-8));
    assert!(matches!(
        UniversalJoint::new(Vector3::unit_x(), Vector3::unit_x()),
        Err(KinematicsError::InvalidJointAxis { .. })
    ));
}

#[test]
fn planar_joint_uses_orthonormal_basis() {
    let joint = PlanarJoint::new(Vector3::unit_x(), Vector3::unit_y()).expect("joint");
    let transform = joint.transform(&[3.0, -4.0, 0.5]).expect("transform");
    assert_translation(transform, [3.0, -4.0, 0.0]);
    assert_rotation(
        transform.rotation(),
        UnitQuaternion::from_axis_angle(Vector3::unit_z(), 0.5).expect("rotation"),
    );
    assert!(matches!(
        PlanarJoint::new(Vector3::unit_x(), Vector3::unit_x()),
        Err(KinematicsError::InvalidJointAxis { .. })
    ));
}

#[test]
fn spherical_joint_has_six_fewer_position_than_tangent_coordinates() {
    let joint = SphericalJoint::new();
    assert_eq!(joint.position_dimension(), 4);
    assert_eq!(joint.tangent_dimension(), 3);
    let mut neutral = [0.0; 4];
    joint.neutral(&mut neutral).expect("neutral");
    assert_eq!(neutral, [1.0, 0.0, 0.0, 0.0]);
    let increment = Vector3::new(0.2, -0.3, 0.4).expect("increment");
    let mut next = [0.0; 4];
    joint
        .integrate(&neutral, increment.as_array(), &mut next)
        .expect("integrate");
    let expected = UnitQuaternion::exp(increment).expect("exponential");
    assert_rotation(
        UnitQuaternion::from_unit_components(next).expect("unit"),
        expected,
    );
    let mut difference = [0.0; 3];
    joint
        .difference(&neutral, &next, &mut difference)
        .expect("difference");
    let difference = Vector3::from_array(difference).expect("difference vector");
    assert!((difference.norm().expect("norm") - increment.norm().expect("norm")).abs() < 1e-10);
    assert_eq!(
        UnitQuaternion::from_unit_components([0.5, 0.0, 0.0, 0.0]),
        Err(boundless_kinematics::math::MathError::InvalidQuaternion)
    );
    assert!(matches!(
        joint.transform(&[2.0, 0.0, 0.0, 0.0]),
        Err(KinematicsError::Math(_))
    ));
}

#[test]
fn floating_joint_product_manifold_integration_is_consistent() {
    let joint = FloatingJoint::new();
    assert_eq!(joint.position_dimension(), 7);
    assert_eq!(joint.tangent_dimension(), 6);
    let mut neutral = [0.0; 7];
    joint.neutral(&mut neutral).expect("neutral");
    let increment = [1.0, -2.0, 3.0, 0.1, 0.2, -0.1];
    let mut next = [0.0; 7];
    joint
        .integrate(&neutral, &increment, &mut next)
        .expect("integrate");
    assert_eq!(&next[..3], &[1.0, -2.0, 3.0]);
    assert_rotation(
        UnitQuaternion::from_unit_components([next[3], next[4], next[5], next[6]]).expect("unit"),
        UnitQuaternion::exp(Vector3::new(0.1, 0.2, -0.1).expect("rotation")).expect("exp"),
    );
    let mut difference = [0.0; 6];
    joint
        .difference(&neutral, &next, &mut difference)
        .expect("difference");
    let tolerance = boundless_kinematics::math::Tolerance::new(1e-10, 1e-10).expect("tolerance");
    assert!(
        Vector3::from_array([difference[0], difference[1], difference[2]])
            .expect("translation")
            .approximately_equals(&Vector3::new(1.0, -2.0, 3.0).expect("expected"), tolerance)
    );
    assert!((difference[3] - 0.1).abs() < 1e-10);
    assert!((difference[4] - 0.2).abs() < 1e-10);
    assert!((difference[5] + 0.1).abs() < 1e-10);
}

#[test]
fn analytical_twists_match_numerical_body_derivatives() {
    let joints: Vec<Box<dyn JointModel>> = vec![
        Box::new(PrismaticJoint::new(Vector3::new(1.0, 2.0, -1.0).expect("axis")).expect("joint")),
        Box::new(RevoluteJoint::new(Vector3::new(1.0, -2.0, 0.5).expect("axis")).expect("joint")),
        Box::new(
            HelicalJoint::new(Vector3::new(0.0, 0.0, 1.0).expect("axis"), 0.3).expect("joint"),
        ),
    ];
    for joint in joints {
        let configuration = [0.4];
        let mut twist = [0.0; 6];
        assert!(
            joint
                .tangent_derivative(&configuration, &mut twist)
                .expect("derivative")
        );
        let step = 1e-6;
        let mut plus = [0.0; 1];
        joint
            .integrate(&configuration, &[step], &mut plus)
            .expect("integrate");
        let base = joint.transform(&configuration).expect("base");
        let advanced = joint.transform(&plus).expect("advanced");
        let delta = base
            .inverse()
            .expect("inverse")
            .compose(&advanced)
            .expect("compose");
        let angular = delta.rotation().log().expect("log");
        let linear = delta.translation();
        for index in 0..3 {
            assert!((twist[index] - angular.as_array()[index] / step).abs() < 1e-4);
            assert!((twist[index + 3] - linear.as_array()[index] / step).abs() < 1e-4);
        }
    }
}
