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
 * Verify that an extension written against the SDK uses core interpolation.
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
 * Affine projection must never replace a curved path with its endpoint chord.
 */
#[test]
fn sequence_blocks_require_affine_progress() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("slide")
        .linear("lift")
        .build()?;
    let feed = FeedRate::millimeters_per_second(2.0)?;
    let line = LinearPath::new(axes.position([0.0, 0.0])?, axes.position([4.0, 8.0])?)?;
    MotionBlock::from_path(&line, feed)?;
    assert!(matches!(
        MotionBlock::from_path(&QuadraticPath(axes), feed),
        Err(PlanningError::UnsupportedGeometry)
    ));
    Ok(())
}
