use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolverWorkspace,
};
use boundless_kinematics::{Transform3, Vector3};
use boundless_standard::kinematics::CartesianXYZCTable;

/**
 * Evaluate and solve an XYZC target with an offset workpiece on the rotary table.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let model = CartesianXYZCTable::builder()
        .with_workpiece_placement(Transform3::from_translation(10.0, 0.0, 0.0)?)
        .build()?;
    let compiled = model.compile()?;
    let mut configuration = compiled.neutral_configuration()?;
    configuration.set_joint(model.joints().x, &[100.0])?;
    configuration.set_joint(model.joints().y, &[20.0])?;
    configuration.set_joint(model.joints().z, &[50.0])?;
    configuration.set_joint(model.joints().c, &[90.0_f64.to_radians()])?;
    let mut runtime = compiled.create_runtime()?;
    runtime.evaluate(&configuration)?;
    let relative = runtime.relative_transform(model.frames().workpiece, model.frames().tool_tcp)?;
    println!(
        "rotary-table tool relative to workpiece: [{:.3}, {:.3}, {:.3}]",
        relative.translation().x(),
        relative.translation().y(),
        relative.translation().z()
    );

    let target = Vector3::new(100.0, 20.0, 50.0)?;
    let task = model.task(target, 90.0_f64.to_radians())?;
    let problem = KinematicProblem::new(compiled.clone(), task, compiled.neutral_configuration()?)?;
    let mut workspace = SolverWorkspace::new(compiled)?;
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new().solve(&problem, &mut workspace, &mut solution)?;
    if let Some(solved) = solution.configuration() {
        println!(
            "inverse solution: X={:.3} Y={:.3} Z={:.3} C={:.3} deg",
            solved.joint_coordinates(model.joints().x)?[0],
            solved.joint_coordinates(model.joints().y)?[0],
            solved.joint_coordinates(model.joints().z)?[0],
            solved.joint_coordinates(model.joints().c)?[0].to_degrees()
        );
    }
    Ok(())
}
