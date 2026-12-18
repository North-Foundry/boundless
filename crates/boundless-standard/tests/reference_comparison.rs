use boundless_kinematics::Tolerance;
use boundless_standard::kinematics::{CartesianXYZCHead, CartesianXYZCTable};

#[test]
fn rotary_head_and_rotary_table_share_runtime_but_differ_by_topology() {
    let head = CartesianXYZCHead::builder().build().expect("head");
    let table = CartesianXYZCTable::builder().build().expect("table");
    let head_compiled = head.compile().expect("head compile");
    let table_compiled = table.compile().expect("table compile");
    let mut head_configuration = head_compiled.neutral_configuration().expect("neutral");
    head_configuration
        .set_joint(head.joints().x, &[100.0])
        .expect("x");
    head_configuration
        .set_joint(head.joints().y, &[20.0])
        .expect("y");
    head_configuration
        .set_joint(head.joints().z, &[50.0])
        .expect("z");
    head_configuration
        .set_joint(head.joints().c, &[std::f64::consts::FRAC_PI_2])
        .expect("c");
    let mut table_configuration = table_compiled.neutral_configuration().expect("neutral");
    table_configuration
        .set_joint(table.joints().x, &[100.0])
        .expect("x");
    table_configuration
        .set_joint(table.joints().y, &[20.0])
        .expect("y");
    table_configuration
        .set_joint(table.joints().z, &[50.0])
        .expect("z");
    table_configuration
        .set_joint(table.joints().c, &[std::f64::consts::FRAC_PI_2])
        .expect("c");
    let mut head_runtime = head_compiled.create_runtime().expect("head runtime");
    head_runtime
        .evaluate(&head_configuration)
        .expect("head evaluate");
    let mut table_runtime = table_compiled.create_runtime().expect("table runtime");
    table_runtime
        .evaluate(&table_configuration)
        .expect("table evaluate");
    let tolerance = Tolerance::new(1e-9, 1e-9).expect("tolerance");
    let head_relative = head_runtime
        .relative_transform(head.frames().workpiece, head.frames().tool_tcp)
        .expect("head relative")
        .translation();
    let table_relative = table_runtime
        .relative_transform(table.frames().workpiece, table.frames().tool_tcp)
        .expect("table relative")
        .translation();
    assert!(head_relative.approximately_equals(
        &boundless_kinematics::Vector3::new(100.0, 20.0, 50.0).expect("reference"),
        tolerance
    ));
    assert!(table_relative.approximately_equals(
        &boundless_kinematics::Vector3::new(-20.0, 100.0, 50.0).expect("reference"),
        tolerance
    ));
    assert_ne!(
        head_compiled.model_identity(),
        table_compiled.model_identity()
    );
}
