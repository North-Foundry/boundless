use boundless_kinematics::tasks::KinematicTask;
use boundless_kinematics::{MachineKinematics, Transform3, Vector3};
use boundless_standard::kinematics::{BedSlinger, CartesianXYZCHead, CartesianXYZCTable};

/**
 * Check the shared interface with translated tool and workpiece frames.
 */
fn check_machine(machine: &dyn MachineKinematics) {
    let compiled = machine.compile().expect("compile");
    let configuration = compiled.neutral_configuration().expect("neutral");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&configuration).expect("evaluate");

    let target = Vector3::new(7.0, 8.0, 9.0).expect("target");
    let task = machine.position_task(target);
    assert_eq!(task.reference(), machine.workpiece_frame());
    assert_eq!(task.target_frame(), machine.tool_frame());
    task.validate(&compiled).expect("task frames");
    let relative = runtime
        .relative_transform(task.reference(), task.target_frame())
        .expect("tool relative to workpiece");
    let position = relative.translation();
    for (actual, expected) in position.as_array().iter().zip([2.0, 2.0, 2.0]) {
        assert!((actual - expected).abs() < 1e-10);
    }
    let mut residual = [0.0; 3];
    task.residual(position.as_array(), &mut residual)
        .expect("residual");
    for (actual, expected) in residual.iter().zip([-5.0, -6.0, -7.0]) {
        assert!((actual - expected).abs() < 1e-10);
    }
}

/**
 * Exercise all reference topologies through the same object safe interface.
 */
#[test]
fn interchangeable_machine_topologies() {
    let tool = Transform3::from_translation(3.0, 4.0, 5.0).expect("tool placement");
    let workpiece = Transform3::from_translation(1.0, 2.0, 3.0).expect("workpiece placement");
    let bed = BedSlinger::builder()
        .with_nozzle_placement(tool)
        .with_build_plate_placement(workpiece)
        .build()
        .expect("bed slinger");
    let head = CartesianXYZCHead::builder()
        .with_tool_placement(tool)
        .with_workpiece_placement(workpiece)
        .build()
        .expect("rotary head");
    let table = CartesianXYZCTable::builder()
        .with_tool_placement(tool)
        .with_workpiece_placement(workpiece)
        .build()
        .expect("rotary table");

    for machine in [&bed as &dyn MachineKinematics, &head, &table] {
        check_machine(machine);
    }
}
