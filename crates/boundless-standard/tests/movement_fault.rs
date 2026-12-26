use std::time::Duration;

use boundless_sdk::{AxisSpace, MotionError, MotionExecutor, Scalar};
use boundless_standard::TimedMovementPrimitive;

struct FailsInsidePath {
    axis_space: boundless_sdk::AxisSpace,
}

impl boundless_sdk::Path for FailsInsidePath {
    /**
     * Return the path's fixed one-axis space.
     */
    fn axis_space(&self) -> &boundless_sdk::AxisSpace {
        &self.axis_space
    }

    /**
     * Fail at interior progress while preserving valid exact endpoints.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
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
fn executor_keeps_typed_motion_error_from_primitive_fault() {
    let axis_space = AxisSpace::builder().linear("slide").build().unwrap();
    let path = FailsInsidePath {
        axis_space: axis_space.clone(),
    };
    let movement = boundless_sdk::TimedMovement::new(path, Duration::from_millis(2)).unwrap();
    let mut executor = MotionExecutor::new(movement.start().clone()).unwrap();
    executor
        .enqueue(TimedMovementPrimitive::borrowed(&movement))
        .unwrap();
    executor.start().unwrap();
    let error = executor.tick(Duration::from_millis(1)).unwrap_err();
    assert_eq!(
        error
            .fault()
            .unwrap()
            .cause()
            .unwrap()
            .downcast_ref::<MotionError>(),
        Some(&MotionError::InvalidProgress(0.5))
    );
}
