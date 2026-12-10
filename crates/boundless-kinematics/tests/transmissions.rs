use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::joints::PrismaticJoint;
use boundless_kinematics::transmissions::{AffineTransmission, DirectTransmission, Transmission};
use boundless_kinematics::{DenseMatrix, KinematicsError};
use boundless_kinematics::{Transform3, Vector3};

#[test]
fn affine_reference_case_maps_two_actuators_to_two_joints() {
    let matrix = DenseMatrix::new(2, 2, vec![0.5, 0.5, 0.5, -0.5]).expect("matrix");
    let transmission = AffineTransmission::new(matrix, vec![0.0, 0.0]).expect("transmission");
    let mut output = [0.0; 2];
    transmission
        .apply(&[10.0, 4.0], &mut output)
        .expect("apply");
    assert_eq!(output, [7.0, 3.0]);
    let mut inverse = [0.0; 2];
    transmission
        .apply_inverse(&output, &mut inverse)
        .expect("inverse");
    assert!((inverse[0] - 10.0).abs() < 1e-12);
    assert!((inverse[1] - 4.0).abs() < 1e-12);
    assert_eq!(transmission.input_dimension(), 2);
    assert_eq!(transmission.output_dimension(), 2);
}

#[test]
fn rectangular_affine_transmission_has_explicit_inverse_error() {
    let matrix = DenseMatrix::new(2, 1, vec![1.0, 2.0]).expect("matrix");
    let transmission = AffineTransmission::new(matrix, vec![0.0, 0.0]).expect("transmission");
    let mut output = [0.0; 2];
    transmission.apply(&[3.0], &mut output).expect("apply");
    assert_eq!(output, [3.0, 6.0]);
    let mut inverse = [0.0; 1];
    assert!(matches!(
        transmission.apply_inverse(&output, &mut inverse),
        Err(KinematicsError::UnsupportedTransmissionInverse { .. })
    ));
}

#[test]
fn direct_transmission_rejects_dimension_mismatch() {
    let transmission = DirectTransmission::new(2).expect("transmission");
    let mut output = [0.0; 2];
    assert!(matches!(
        transmission.apply(&[1.0], &mut output),
        Err(KinematicsError::DimensionMismatch {
            expected: 2,
            actual: 1
        })
    ));
    assert!(matches!(
        DirectTransmission::new(0),
        Err(KinematicsError::InvalidTransmission { .. })
    ));
}

#[test]
fn affine_transmission_rejects_offset_dimension_mismatch() {
    let matrix = DenseMatrix::new(2, 2, vec![1.0, 0.0, 0.0, 1.0]).expect("matrix");
    assert!(matches!(
        AffineTransmission::new(matrix, vec![0.0]),
        Err(KinematicsError::DimensionMismatch {
            expected: 2,
            actual: 1
        })
    ));
}

#[test]
fn overlapping_transmission_writers_are_rejected() {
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
    let first = builder.add_actuator("first", 1).expect("first actuator");
    let second = builder.add_actuator("second", 1).expect("second actuator");
    let target =
        boundless_kinematics::graph::JointCoordinateTarget::new(joint, 0, 1).expect("target");
    builder
        .add_transmission(
            first,
            DirectTransmission::new(1).expect("direct"),
            vec![target],
        )
        .expect("first transmission");
    assert!(matches!(
        builder.add_transmission(
            second,
            DirectTransmission::new(1).expect("direct"),
            vec![target],
        ),
        Err(KinematicsError::InvalidTransmission { .. })
    ));
}

#[test]
fn unattached_actuators_are_rejected_at_graph_validation() {
    let mut builder = KinematicGraphBuilder::new();
    builder.add_link("base").expect("base");
    builder.add_actuator("unused", 1).expect("actuator");
    assert!(matches!(
        builder.build(),
        Err(KinematicsError::InvalidTransmission { .. })
    ));
}
