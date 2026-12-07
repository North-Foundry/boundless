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
