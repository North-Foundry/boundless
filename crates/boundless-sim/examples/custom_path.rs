use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_sim::Simulation;

/**
 * A two-dimensional parabolic arch from the origin to (10, 0).
 */
struct ArchPath {
    axis_space: AxisSpace,
}

impl Path for ArchPath {
    /**
     * Return the coordinate space used by this externally defined path.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.axis_space
    }

    /**
     * Sample the arch, whose exact midpoint is (5, 4).
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(self.axis_space(), progress, output)?;
        output[0] = 10.0 * progress;
        output[1] = 16.0 * progress * (1.0 - progress);
        Ok(())
    }
}

/**
 * Run an SDK-owned custom path through the regular simulation interpolator.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder().linear("X").linear("Y").build()?;
    let path = ArchPath {
        axis_space: axis_space.clone(),
    };
    let movement = TimedMovement::new(path, Duration::from_secs(2))?;
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position([0.0, 0.0])
        .cycle_time(Duration::from_millis(100))
        .build()?;
    simulation.append(movement)?;

    let trace = simulation.run()?;
    assert!(trace.metadata().movements()[0].path_velocity().is_none());
    assert!(trace.samples()[1].commanded_velocity().is_none());
    trace.export_csv("output/custom_path.csv")?;

    Ok(())
}
