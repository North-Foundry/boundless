use std::time::Duration;

use boundless_core::{AxisSpace, LinearPath, MotionError, Path, TimedMovement};
use boundless_math::Scalar;

/**
 * Check explicit elapsed times, exact endpoints, and invalid temporal inputs.
 */
#[test]
fn maps_elapsed_time_to_progress() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let start = space.position([-0.0; 3]).unwrap();
    let target = space.position([10.0, 20.0, 30.0]).unwrap();
    let path = LinearPath::new(start, target).unwrap();
    assert!(matches!(
        TimedMovement::new(path.clone(), Duration::ZERO),
        Err(MotionError::ZeroDuration)
    ));
    let movement = TimedMovement::new(path, Duration::from_secs(2)).unwrap();
    let mut output = [0.0; 3];
    movement.sample(Duration::ZERO, &mut output).unwrap();
    assert_eq!(output.map(Scalar::to_bits), [(-0.0_f64).to_bits(); 3]);
    movement
        .sample(Duration::from_millis(500), &mut output)
        .unwrap();
    assert_eq!(output, [2.5, 5.0, 7.5]);
    assert_eq!(
        movement
            .position_at(Duration::from_secs(2))
            .unwrap()
            .as_slice(),
        [10.0, 20.0, 30.0]
    );
    assert!(matches!(
        movement.sample(Duration::from_millis(2001), &mut output),
        Err(MotionError::ElapsedOutOfRange { .. })
    ));
    assert!(matches!(
        movement.sample(Duration::ZERO, &mut []),
        Err(MotionError::OutputDimension { .. })
    ));
    assert!(matches!(
        movement.sample(Duration::from_secs(1), &mut []),
        Err(MotionError::OutputDimension { .. })
    ));
}

struct MissingCoordinate {
    axis_space: AxisSpace,
    omit_endpoint: bool,
}

impl Path for MissingCoordinate {
    /**
     * Return the single-axis space for a deliberately broken extension.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.axis_space
    }

    /**
     * Leave a sample unwritten at an endpoint or at an interior time.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        if if self.omit_endpoint {
            progress == 1.0
        } else {
            progress == 0.5
        } {
            return Ok(());
        }
        output[0] = progress;
        Ok(())
    }
}

/**
 * Verify the interpolator rejects incomplete output even with a reused buffer.
 */
#[test]
fn rejects_broken_external_paths() {
    let axis_space = AxisSpace::builder().linear("actuator").build().unwrap();
    let duration = Duration::from_secs(2);
    let path = MissingCoordinate {
        axis_space: axis_space.clone(),
        omit_endpoint: true,
    };
    assert!(matches!(
        TimedMovement::new(path, duration),
        Err(MotionError::NonFiniteCoordinate { index: 0 })
    ));
    let path = MissingCoordinate {
        axis_space,
        omit_endpoint: false,
    };
    let movement = TimedMovement::new(path, duration).unwrap();
    assert!(matches!(
        movement.sample(Duration::from_secs(1), &mut [1.0]),
        Err(MotionError::NonFiniteCoordinate { index: 0 })
    ));
}

/**
 * Preserve an exact progress ratio even when duration and elapsed time each
 * exceed the exact integer range of binary64 coordinates.
 */
#[test]
fn large_durations_preserve_exact_ratios() {
    let space = AxisSpace::builder().linear("slide").build().unwrap();
    let scale = (1_u64 << 54) as Scalar;
    let path = LinearPath::new(
        space.position([-3.0 * scale]).unwrap(),
        space.position([scale]).unwrap(),
    )
    .unwrap();
    let time_unit = (1_u64 << 53) + 1;
    let movement =
        TimedMovement::from_boxed(Box::new(path), Duration::from_nanos(4 * time_unit)).unwrap();
    assert_eq!(
        movement
            .position_at(Duration::from_nanos(3 * time_unit))
            .unwrap()
            .as_slice(),
        [0.0]
    );
}

/**
 * Expose the same precise progress for independent consumers and motion sampling.
 */
#[test]
fn progress_at_preserves_endpoints_and_validates_elapsed_time() {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    let path =
        LinearPath::new(axes.position([0.0]).unwrap(), axes.position([4.0]).unwrap()).unwrap();
    let duration = Duration::MAX;
    let movement = TimedMovement::new(path, duration).unwrap();

    assert_eq!(movement.progress_at(Duration::ZERO), Ok(0.0));
    assert_eq!(movement.progress_at(duration), Ok(1.0));
    assert_eq!(movement.progress_at(duration / 2), Ok(0.5));
    let before_end = duration - Duration::from_nanos(1);
    assert_eq!(movement.progress_at(before_end), Ok(f64::next_down(1.0)));

    let duration = Duration::from_secs(2);
    let elapsed = Duration::from_secs(3);
    let path =
        LinearPath::new(axes.position([0.0]).unwrap(), axes.position([4.0]).unwrap()).unwrap();
    let movement = TimedMovement::new(path, duration).unwrap();
    assert_eq!(
        movement.progress_at(elapsed),
        Err(MotionError::ElapsedOutOfRange { elapsed, duration })
    );
}
