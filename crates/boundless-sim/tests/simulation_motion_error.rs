use std::time::Duration;

use boundless_core::{AxisSpace, MotionError};
use boundless_sim::{Simulation, SimulationError};

struct FailsInsidePath {
    axis_space: boundless_core::AxisSpace,
}

impl boundless_core::Path for FailsInsidePath {
    /**
     * Return the path's fixed one-axis space.
     */
    fn axis_space(&self) -> &boundless_core::AxisSpace {
        &self.axis_space
    }

    /**
     * Fail at interior progress while preserving valid exact endpoints.
     */
    fn sample(&self, progress: f64, output: &mut [f64]) -> Result<(), MotionError> {
        if progress == 0.0 {
            output[0] = 0.0;
            Ok(())
        } else if progress == 1.0 {
            output[0] = 1.0;
            Ok(())
        } else {
            Err(MotionError::InvalidProgress(progress))
        }
    }
}

/**
 * Preserve MotionError when a borrowed timed movement fails during execution.
 */
#[test]
fn simulation_keeps_typed_motion_error_from_primitive_fault() {
    let axis_space = AxisSpace::builder().linear("slide").build().unwrap();
    let path = FailsInsidePath {
        axis_space: axis_space.clone(),
    };
    let movement = boundless_core::TimedMovement::new(path, Duration::from_millis(2)).unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position([0.0])
        .cycle_time(Duration::from_millis(1))
        .build()
        .unwrap();
    simulation.append(movement).unwrap();
    assert_eq!(
        simulation.run(),
        Err(SimulationError::Motion(MotionError::InvalidProgress(0.5)))
    );
}
