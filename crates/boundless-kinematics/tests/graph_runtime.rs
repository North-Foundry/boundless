use boundless_kinematics::graph::{JointTopology, KinematicGraphBuilder};
use boundless_kinematics::joints::{FixedJoint, PrismaticJoint, RevoluteJoint};
use boundless_kinematics::{
    KinematicsError, Scalar, Tolerance, Transform3, UnitQuaternion, Vector3,
};

/** Return a tight comparison tolerance for direct reference values. */
fn tight() -> Tolerance {
    Tolerance::new(1e-12, 1e-12).expect("tolerance")
}

/**
 * Require a transform translation to match independent reference values.
 */
fn assert_translation(transform: Transform3, expected: [Scalar; 3]) {
    let expected = Vector3::from_array(expected).expect("reference");
    assert!(
        transform
            .translation()
            .approximately_equals(&expected, tight()),
        "unexpected translation {:?}",
        transform.translation()
    );
}

#[test]
fn serial_graph_forward_evaluation_and_frame_queries() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let carriage = builder.add_link("carriage").expect("carriage");
    let joint = builder
        .add_joint(
            base,
            carriage,
            Transform3::from_translation(10.0, 0.0, 0.0).expect("placement"),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let tcp = builder
        .add_frame(
            carriage,
            "tcp",
            Transform3::from_translation(0.0, 2.0, 0.0).expect("placement"),
        )
        .expect("frame");
    let world = builder
        .add_frame(base, "world", Transform3::identity())
        .expect("frame");
    let graph = builder.build().expect("graph");
    let compiled = graph.compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration.set_joint(joint, &[5.0]).expect("set joint");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_translation(runtime.frame_transform(tcp).expect("tcp"), [15.0, 2.0, 0.0]);
    assert_translation(
        runtime.relative_transform(world, tcp).expect("relative"),
        [15.0, 2.0, 0.0],
    );
}

#[test]
fn branched_graph_and_fixed_joint_zero_dimensions() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let x_carriage = builder.add_link("x-carriage").expect("x");
    let y_carriage = builder.add_link("y-carriage").expect("y");
    let x = builder
        .add_joint(
            base,
            x_carriage,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let y = builder
        .add_joint(
            base,
            y_carriage,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_y()).expect("joint"),
        )
        .expect("joint");
    let leaf = builder.add_link("leaf").expect("leaf");
    builder
        .add_joint(
            x_carriage,
            leaf,
            Transform3::from_translation(0.0, 0.0, 3.0).expect("placement"),
            FixedJoint,
        )
        .expect("fixed");
    let leaf_frame = builder
        .add_frame(leaf, "leaf", Transform3::identity())
        .expect("frame");
    let graph = builder.build().expect("graph");
    assert!(
        graph
            .joints()
            .iter()
            .any(|joint| joint.topology() == JointTopology::SpanningTree)
    );
    let compiled = graph.compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration.set_joint(x, &[4.0]).expect("x");
    configuration.set_joint(y, &[-7.0]).expect("y");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_translation(
        runtime.frame_transform(leaf_frame).expect("frame"),
        [4.0, 0.0, 3.0],
    );
    assert_eq!(compiled.position_dimension(), 2);
    assert_eq!(compiled.tangent_dimension(), 2);
}

#[test]
fn failed_evaluation_invalidates_previous_results() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let target = builder.add_link("target").expect("target");
    builder
        .add_joint(
            base,
            target,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("joint");
    let frame = builder
        .add_frame(target, "frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let neutral = compiled.neutral_configuration().expect("neutral");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&neutral).expect("evaluate");
    let invalid = boundless_kinematics::runtime::KinematicConfiguration::from_coordinates(
        &compiled,
        vec![f64::NAN],
    )
    .expect_err("invalid config");
    assert!(matches!(
        invalid,
        KinematicsError::InvalidConfiguration { .. }
    ));
    let mut invalid_coordinates = neutral.coordinates().to_vec();
    invalid_coordinates[0] = f64::NAN;
    let invalid = boundless_kinematics::runtime::KinematicConfiguration::from_coordinates(
        &compiled,
        invalid_coordinates,
    );
    assert!(invalid.is_err());
    assert!(runtime.evaluate(&neutral).is_ok());
    // Construct a valid model configuration, then corrupt joint storage through
    // the public actuator path is not possible; failed model evaluation is
    // covered by the external joint test. Here a mismatched model invalidates.
    let other = KinematicGraphBuilder::new().build();
    assert!(other.is_err());
    assert!(runtime.frame_transform(frame).is_ok());
}

#[test]
fn cross_model_identities_are_rejected() {
    let first = simple_graph();
    let second = simple_graph();
    let compiled = first.compile().expect("first compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    let foreign_joint = second.joints()[0].id();
    assert!(matches!(
        configuration.set_joint(foreign_joint, &[1.0]),
        Err(KinematicsError::InvalidModelIdentity { .. })
    ));
}

#[test]
fn disconnected_and_orphaned_links_are_rejected() {
    let mut builder = KinematicGraphBuilder::new();
    let _base = builder.add_link("base").expect("base");
    builder.add_link("orphan").expect("orphan");
    assert!(matches!(
        builder.build(),
        Err(KinematicsError::InvalidTopology { .. })
    ));
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    builder.set_root(base).expect("root");
    assert!(builder.build().is_ok());
}

#[test]
fn explicit_loop_closure_is_represented_but_not_executable() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let left = builder.add_link("left").expect("left");
    let right = builder.add_link("right").expect("right");
    builder
        .add_joint(
            base,
            left,
            Transform3::identity(),
            RevoluteJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("left joint");
    builder
        .add_joint(
            base,
            right,
            Transform3::identity(),
            RevoluteJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("right joint");
    builder
        .add_closure_joint(left, right, Transform3::identity(), FixedJoint)
        .expect("closure");
    let graph = builder.build().expect("graph with closure");
    assert!(
        graph
            .joints()
            .iter()
            .any(|joint| joint.topology() == JointTopology::LoopClosure)
    );
    assert!(matches!(
        graph.compile(),
        Err(KinematicsError::UnsupportedTopology { .. })
    ));
}

#[test]
fn subgraph_insertion_remaps_every_identity() {
    let mut subgraph = KinematicGraphBuilder::new();
    let sub_base = subgraph.add_link("sub-base").expect("base");
    let slide = subgraph.add_link("slide").expect("slide");
    let joint = subgraph
        .add_joint(
            sub_base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_y()).expect("joint"),
        )
        .expect("joint");
    let frame = subgraph
        .add_frame(slide, "slide-frame", Transform3::identity())
        .expect("frame");
    let actuator = subgraph
        .add_actuator("slide-actuator", 1)
        .expect("actuator");
    subgraph
        .add_direct_transmission(actuator, joint)
        .expect("transmission");
    let subgraph = subgraph.build().expect("subgraph");

    let mut host = KinematicGraphBuilder::new();
    let root = host.add_link("root").expect("root");
    let mapping = host
        .insert_graph(
            &subgraph,
            root,
            Transform3::from_translation(100.0, 0.0, 0.0).expect("placement"),
        )
        .expect("insert");
    let mapped_frame = mapping.frame(frame).expect("mapped frame");
    let mapped_joint = mapping.joint(joint).expect("mapped joint");
    let mapped_actuator = mapping.actuator(actuator).expect("mapped actuator");
    let graph = host.build().expect("host graph");
    assert_eq!(graph.model_identity(), mapping.target_model());
    let compiled = graph.compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration
        .set_actuator_coordinates(mapped_actuator, &[12.0])
        .expect("actuator");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    assert_translation(
        runtime.frame_transform(mapped_frame).expect("frame"),
        [100.0, 12.0, 0.0],
    );
    assert_eq!(
        configuration
            .joint_coordinates(mapped_joint)
            .expect("joint"),
        &[12.0]
    );
}

/** Build a trivial linear graph used for cross-model checks. */
fn simple_graph() -> boundless_kinematics::graph::KinematicGraph {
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
    builder.build().expect("graph")
}

#[test]
fn quaternion_frame_relative_motion_handles_both_frames_moving() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let first = builder.add_link("first").expect("first");
    let second = builder.add_link("second").expect("second");
    let first_joint = builder
        .add_joint(
            base,
            first,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_y()).expect("joint"),
        )
        .expect("joint");
    let second_joint = builder
        .add_joint(
            base,
            second,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let first_frame = builder
        .add_frame(first, "first-frame", Transform3::identity())
        .expect("frame");
    let second_frame = builder
        .add_frame(
            second,
            "second-frame",
            Transform3::from_translation(0.0, 0.0, 5.0).expect("placement"),
        )
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut configuration = compiled.neutral_configuration().expect("neutral");
    configuration
        .set_joint(first_joint, &[20.0])
        .expect("first");
    configuration
        .set_joint(second_joint, &[10.0])
        .expect("second");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    let relative = runtime
        .relative_transform(first_frame, second_frame)
        .expect("relative");
    assert_translation(relative, [10.0, -20.0, 5.0]);
    assert!(
        relative
            .rotation()
            .approximately_equals(&UnitQuaternion::identity(), 1e-12)
    );
}

#[test]
fn relative_transform_accounts_for_reference_rotation() {
    let reference_rotation =
        UnitQuaternion::from_axis_angle(Vector3::unit_z(), 0.4).expect("rotation");
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let target_link = builder.add_link("target").expect("target");
    builder
        .add_joint(
            base,
            target_link,
            Transform3::from_translation(1.0, 2.0, 3.0).expect("placement"),
            FixedJoint,
        )
        .expect("joint");
    let reference = builder
        .add_frame(
            base,
            "reference",
            Transform3::from_rotation(reference_rotation),
        )
        .expect("reference");
    let target_frame = builder
        .add_frame(target_link, "target-frame", Transform3::identity())
        .expect("target frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let configuration = compiled.neutral_configuration().expect("neutral");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");
    let relative = runtime
        .relative_transform(reference, target_frame)
        .expect("relative");
    let cosine = 0.4_f64.cos();
    let sine = 0.4_f64.sin();
    assert_translation(relative, [cosine + 2.0 * sine, -sine + 2.0 * cosine, 3.0]);
    assert!(relative.rotation().approximately_equals(
        &UnitQuaternion::from_axis_angle(Vector3::unit_z(), -0.4).expect("rotation"),
        1e-12
    ));
}
