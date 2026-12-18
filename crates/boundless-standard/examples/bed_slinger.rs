use boundless_kinematics::Vector3;
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolverWorkspace,
};
use boundless_standard::kinematics::BedSlinger;

/**
 * Evaluate the bed-slinger geometry and solve a relative nozzle target.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let model = BedSlinger::builder().build()?;
    let compiled = model.compile()?;
    let mut configuration = compiled.neutral_configuration()?;
    configuration.set_joint(model.joints().x, &[100.0])?;
    configuration.set_joint(model.joints().y, &[-80.0])?;
    configuration.set_joint(model.joints().z, &[20.0])?;
    let mut runtime = compiled.create_runtime()?;
    runtime.evaluate(&configuration)?;
    let relative =
        runtime.relative_transform(model.frames().build_plate, model.frames().nozzle_tcp)?;
    println!(
        "nozzle relative to build plate: [{:.3}, {:.3}, {:.3}]",
        relative.translation().x(),
        relative.translation().y(),
        relative.translation().z()
    );

    let target = Vector3::new(50.0, 80.0, 10.0)?;
    let task = model.position_task(target);
    let problem = KinematicProblem::new(compiled.clone(), task, compiled.neutral_configuration()?)?;
    let mut workspace = SolverWorkspace::new(compiled)?;
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::new().solve(&problem, &mut workspace, &mut solution)?;
    if let Some(solved) = solution.configuration() {
        println!(
            "inverse solution: X={:.3} Y={:.3} Z={:.3} after {} iterations",
            solved.joint_coordinates(model.joints().x)?[0],
            solved.joint_coordinates(model.joints().y)?[0],
            solved.joint_coordinates(model.joints().z)?[0],
            solution.iterations()
        );
    }
    Ok(())
}
