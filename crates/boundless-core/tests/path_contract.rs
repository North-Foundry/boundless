use boundless_core::{AxisSpace, MotionError, Path, validate_path_sample};
use boundless_math::Scalar;

struct QuadraticPath(AxisSpace);

impl Path for QuadraticPath {
    /**
     * Return the external path's configured coordinate space.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.0
    }

    /**
     * Write the normalized progress squared on the single axis.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(&self.0, progress, output)?;
        output[0] = progress * progress;
        Ok(())
    }
}

/**
 * Exercise the public path contract through a dynamically dispatched extension.
 */
#[test]
fn external_path_contract() {
    let path: Box<dyn Path> = Box::new(QuadraticPath(
        AxisSpace::builder().linear("slide").build().unwrap(),
    ));
    let mut output = [0.0];
    path.sample(0.5, &mut output).unwrap();
    assert_eq!(output, [0.25]);
    for progress in [-0.01, 1.01, Scalar::INFINITY, Scalar::NAN] {
        assert!(matches!(
            path.sample(progress, &mut output),
            Err(MotionError::InvalidProgress(_))
        ));
    }
    assert!(matches!(
        path.sample(0.5, &mut []),
        Err(MotionError::OutputDimension {
            expected: 1,
            actual: 0
        })
    ));
}

struct ReportedLine(AxisSpace, Scalar, [Scalar; 1]);

impl Path for ReportedLine {
    /**
     * Use the supplied single axis.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.0
    }

    /**
     * Opt into affine planning.
     */
    fn has_linear_progress(&self) -> bool {
        true
    }

    /**
     * Supply a deliberately inconsistent extension claim.
     */
    fn local_displacement(&self) -> Option<&[Scalar]> {
        Some(&self.2)
    }

    /**
     * Write the represented endpoint difference independently of that claim.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(&self.0, progress, output)?;
        output[0] = self.1.mul_add(progress, 1.0);
        Ok(())
    }
}

/**
 * Coordinate roundoff alone cannot justify erasing, inventing or reversing motion.
 */
#[test]
fn external_displacement_must_preserve_moving_axes() {
    use boundless_core::{FeedRate, MotionBlock, PlanningError};
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    let feed = FeedRate::millimeters_per_second(1.0).unwrap();
    let step = Scalar::EPSILON;
    for (actual, reported) in [(0.0, step), (step, 0.0), (step, -step)] {
        let path = ReportedLine(axes.clone(), actual, [reported]);
        assert!(matches!(
            MotionBlock::from_path(&path, feed),
            Err(PlanningError::UnsupportedGeometry)
        ));
    }
    let path = ReportedLine(axes, step, [step]);
    let block = MotionBlock::from_path(&path, feed).unwrap().protect_after();
    assert!(block.is_protected_after());
    assert!(!block.requires_stop());
}
