use std::time::Duration;

use boundless_sdk::prelude::*;

struct QuadraticPath(AxisSpace);

impl Path for QuadraticPath {
    /**
     * Return the external path's own coordinate definition.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.0
    }

    /**
     * Follow a quadratic second coordinate as progress advances.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(&self.0, progress, output)?;
        output.copy_from_slice(&[4.0 * progress, 8.0 * progress.powi(2)]);
        Ok(())
    }
}

/**
 * Verify that an extension written against the facade uses core interpolation.
 */
#[test]
fn external_geometry_uses_core_interpolator() {
    let space = AxisSpace::builder()
        .linear("arc")
        .generic("height", "ticks")
        .build()
        .unwrap();
    let movement = TimedMovement::new(QuadraticPath(space), Duration::from_millis(2)).unwrap();
    let mut buffer = [0.0; 2];
    movement
        .sample(Duration::from_millis(1), &mut buffer)
        .unwrap();
    assert_eq!(buffer, [2.0, 2.0]);
}

/**
 * Run and export an external geometry using only the facade and std.
 */
#[cfg(feature = "simulation")]
#[test]
fn external_geometry_runs_and_exports_through_sdk() {
    let space = AxisSpace::builder()
        .linear("arc")
        .linear("height")
        .build()
        .unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(space.clone())
        .initial_position([0.0; 2])
        .build()
        .unwrap();
    simulation
        .append(TimedMovement::new(QuadraticPath(space), Duration::from_millis(2)).unwrap())
        .unwrap();
    let trace = simulation.run().unwrap();
    assert_eq!(trace.samples()[1].coordinates(), [2.0, 2.0]);
    assert_eq!(trace.samples()[2].coordinates(), [4.0, 8.0]);
    assert!(trace.samples()[1].commanded_velocity().is_none());
    let directory = tempfile::tempdir().unwrap();
    let paths = trace
        .export_csv(directory.path().join("custom.csv"))
        .unwrap();
    let csv = std::fs::read_to_string(paths.csv).unwrap();
    assert_eq!(csv.lines().nth(2), Some("1,1000000,0,2,2,,,"));
    assert!(paths.metadata.is_file());
}
