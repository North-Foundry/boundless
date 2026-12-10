use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::joints::{FixedJoint, PrismaticJoint, RevoluteJoint};
use boundless_kinematics::{KinematicsError, Transform3, Vector3};

#[test]
fn fixed_only_graph_uses_empty_configuration() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let frame = builder
        .add_frame(
            base,
            "frame",
            Transform3::from_translation(1.0, 2.0, 3.0).expect("placement"),
        )
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    assert_eq!(compiled.position_dimension(), 0);
    assert_eq!(compiled.tangent_dimension(), 0);
    let configuration = compiled.neutral_configuration().expect("neutral");
    assert!(configuration.coordinates().is_empty());
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_eq!(
        runtime.frame_transform(frame).expect("frame"),
        Transform3::from_translation(1.0, 2.0, 3.0).expect("reference")
    );
}

#[test]
fn independent_runtimes_share_one_compiled_model() {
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
        .add_frame(slide, "frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut first = compiled.create_runtime().expect("first");
    let mut second = compiled.create_runtime().expect("second");
    let mut first_configuration = compiled.neutral_configuration().expect("neutral");
    first_configuration
        .set_joint(joint, &[1.0])
        .expect("first set");
    let mut second_configuration = compiled.neutral_configuration().expect("neutral");
    second_configuration
        .set_joint(joint, &[-2.0])
        .expect("second set");
    first
        .evaluate(&first_configuration)
        .expect("first evaluate");
    second
        .evaluate(&second_configuration)
        .expect("second evaluate");
    assert_eq!(
        first
            .frame_transform(frame)
            .expect("first frame")
            .translation()
            .x(),
        1.0
    );
    assert_eq!(
        second
            .frame_transform(frame)
            .expect("second frame")
            .translation()
            .x(),
        -2.0
    );
    let mut foreign_builder = KinematicGraphBuilder::new();
    let foreign_link = foreign_builder.add_link("foreign").expect("foreign");
    let foreign_frame = foreign_builder
        .add_frame(foreign_link, "foreign-frame", Transform3::identity())
        .expect("foreign frame");
    assert!(matches!(
        first.relative_transform(frame, foreign_frame),
        Err(KinematicsError::InvalidModelIdentity { .. })
    ));
}

#[test]
fn multiple_frames_per_link_and_mixed_joint_types() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    let turret = builder.add_link("turret").expect("turret");
    let fixed_tip = builder.add_link("fixed-tip").expect("tip");
    let x = builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("x");
    let turret_joint = builder
        .add_joint(
            slide,
            turret,
            Transform3::from_translation(1.0, 0.0, 0.0).expect("placement"),
            RevoluteJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("turret");
    builder
        .add_joint(
            turret,
            fixed_tip,
            Transform3::from_translation(2.0, 0.0, 0.0).expect("placement"),
            FixedJoint,
        )
        .expect("fixed");
    let first = builder
        .add_frame(
            slide,
            "first",
            Transform3::from_translation(0.0, 1.0, 0.0).expect("frame"),
        )
        .expect("first");
    let second = builder
        .add_frame(
            slide,
            "second",
            Transform3::from_translation(0.0, 2.0, 0.0).expect("frame"),
        )
        .expect("second");
    let tip = builder
        .add_frame(fixed_tip, "tip", Transform3::identity())
        .expect("tip");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    assert_eq!(compiled.position_dimension(), 2);
    assert_eq!(compiled.tangent_dimension(), 2);
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration.set_joint(x, &[5.0]).expect("x");
    configuration
        .set_joint(turret_joint, &[std::f64::consts::FRAC_PI_2])
        .expect("turret");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_eq!(
        runtime
            .frame_transform(first)
            .expect("first")
            .translation()
            .y(),
        1.0
    );
    assert_eq!(
        runtime
            .frame_transform(second)
            .expect("second")
            .translation()
            .y(),
        2.0
    );
    // Slide at X=5, turret at local X=1, fixed tip at local X=2 rotated 90 degrees.
    let tip_position = runtime.frame_transform(tip).expect("tip").translation();
    assert!((tip_position.x() - 6.0).abs() < 1e-12);
    assert!((tip_position.y() - 2.0).abs() < 1e-12);
    assert!(tip_position.z().abs() < 1e-12);
}

#[test]
fn compilation_order_is_deterministic() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let first = builder.add_link("first").expect("first");
    let second = builder.add_link("second").expect("second");
    builder
        .add_joint(
            base,
            first,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("first");
    builder
        .add_joint(
            base,
            second,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_y()).expect("joint"),
        )
        .expect("second");
    let graph = builder.build().expect("graph");
    let first = graph.compile().expect("compile one");
    let second = graph.compile().expect("compile two");
    assert_eq!(first.traversal(), second.traversal());
    assert_eq!(first.position_dimension(), second.position_dimension());
    assert_eq!(first.model_identity(), second.model_identity());
    for (left, right) in first.joints().iter().zip(second.joints()) {
        assert_eq!(left.position_range(), right.position_range());
        assert_eq!(left.tangent_range(), right.tangent_range());
    }
}

#[test]
fn configuration_integration_and_difference_round_trip() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    let turret = builder.add_link("turret").expect("turret");
    builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("x");
    builder
        .add_joint(
            slide,
            turret,
            Transform3::identity(),
            RevoluteJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("c");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let increments = [1.25, -0.375];
    let integrated = seed.integrated(&increments).expect("integrate");
    let mut difference = [0.0; 2];
    seed.difference(&integrated, &mut difference)
        .expect("difference");
    assert!((difference[0] - increments[0]).abs() < 1e-12);
    assert!((difference[1] - increments[1]).abs() < 1e-12);
}

#[test]
fn duplicate_names_multiple_parents_and_invalid_roots_are_rejected() {
    let mut builder = KinematicGraphBuilder::new();
    builder.add_link("duplicate").expect("first");
    assert!(matches!(
        builder.add_link("duplicate"),
        Err(KinematicsError::DuplicateName { .. })
    ));

    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let child = builder.add_link("child").expect("child");
    builder
        .add_joint(
            base,
            child,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("first");
    builder
        .add_joint(
            base,
            child,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_y()).expect("joint"),
        )
        .expect("second");
    assert!(matches!(
        builder.build(),
        Err(KinematicsError::InvalidTopology { .. })
    ));

    let mut first_builder = KinematicGraphBuilder::new();
    let first_root = first_builder.add_link("first-root").expect("root");
    let mut second_builder = KinematicGraphBuilder::new();
    second_builder.add_link("second-root").expect("root");
    assert!(matches!(
        second_builder.set_root(first_root),
        Err(KinematicsError::InvalidModelIdentity { .. })
    ));

    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let child = builder.add_link("child").expect("child");
    builder
        .add_joint(
            child,
            base,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    assert!(matches!(
        builder.build(),
        Err(KinematicsError::InvalidRoot { .. })
    ));
}
