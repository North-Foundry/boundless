use boundless_kinematics::constraints::{
    CoincidentPointConstraint, FrameDistanceConstraint, LinearCoordinateConstraint,
    LoopClosurePoseConstraint,
};
use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::joints::{JointCoordinate, PrismaticJoint};
use boundless_kinematics::{Transform3, Vector3};

#[test]
fn linear_coordinate_constraint_evaluates_reference_equation() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let first = builder.add_link("first").expect("first");
    let second = builder.add_link("second").expect("second");
    let x = builder
        .add_joint(
            base,
            first,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("x");
    let y = builder
        .add_joint(
            base,
            second,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_y()).expect("joint"),
        )
        .expect("y");
    builder
        .add_constraint(
            "q2-minus-two-q1-minus-five",
            LinearCoordinateConstraint::new(
                vec![
                    (JointCoordinate::new(y, 0), 1.0),
                    (JointCoordinate::new(x, 0), -2.0),
                ],
                -5.0,
            )
            .expect("constraint"),
        )
        .expect("mount");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration.set_joint(x, &[1.0]).expect("x");
    configuration.set_joint(y, &[7.0]).expect("y");
    let mut runtime = compiled.create_runtime().expect("runtime");
    assert!(
        runtime
            .constraints_satisfied(&configuration, 1e-12)
            .expect("satisfied")
    );
    configuration.set_joint(y, &[8.0]).expect("y");
    let values = runtime.constraint_values(&configuration).expect("values");
    assert_eq!(values, vec![1.0]);
}

#[test]
fn frame_distance_and_coincident_point_constraints_match_reference() {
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
    let base_frame = builder
        .add_frame(base, "base-frame", Transform3::identity())
        .expect("base frame");
    let slide_frame = builder
        .add_frame(
            slide,
            "slide-frame",
            Transform3::from_translation(1.0, 0.0, 0.0).expect("offset"),
        )
        .expect("slide frame");
    builder
        .add_constraint(
            "distance",
            FrameDistanceConstraint::new(base_frame, slide_frame, 5.0).expect("distance"),
        )
        .expect("distance mount");
    builder
        .add_constraint(
            "coincident",
            CoincidentPointConstraint::new(
                base_frame,
                Vector3::new(0.0, 0.0, 0.0).expect("point"),
                slide_frame,
                Vector3::new(0.0, 0.0, 0.0).expect("point"),
            ),
        )
        .expect("coincident mount");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    assert_eq!(compiled.constraint_dimension(), 4);
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration.set_joint(joint, &[3.0]).expect("joint");
    let mut runtime = compiled.create_runtime().expect("runtime");
    let values = runtime.constraint_values(&configuration).expect("values");
    // Distance is 4 - 5 = -1; coincidence residual is (-4, 0, 0).
    assert!((values[0] + 1.0).abs() < 1e-12);
    assert!((values[1] + 4.0).abs() < 1e-12);
    assert!(values[2].abs() < 1e-12);
    assert!(values[3].abs() < 1e-12);
}

#[test]
fn loop_closure_pose_constraint_uses_shortest_rotation() {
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
        .add_frame(slide, "second", Transform3::identity())
        .expect("second");
    builder
        .add_constraint(
            "loop",
            LoopClosurePoseConstraint::new(first, second, Transform3::identity()),
        )
        .expect("mount");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    let mut runtime = compiled.create_runtime().expect("runtime");
    assert!(
        runtime
            .constraints_satisfied(&configuration, 1e-12)
            .expect("satisfied")
    );
    configuration
        .set_joint(compiled.joints()[0].id(), &[2.0])
        .expect("set");
    let values = runtime.constraint_values(&configuration).expect("values");
    assert_eq!(values, vec![2.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
}
