use std::{cell::Cell, rc::Rc, time::Duration};

use boundless_core::{
    ArcLengthPath, AxisSpace, AxisUnit, DerivativeBounds, MotionError, MotionProfile, Path,
    PathDerivatives, PathLength, ProfileError, ProfileSample, TimedMovement,
};
use boundless_math::Scalar;

#[derive(Clone)]
struct QuadraticProfile {
    duration: Duration,
    calls: Option<Rc<Cell<usize>>>,
    derivatives: bool,
}

impl MotionProfile for QuadraticProfile {
    /**
     * Return the fixed duration used by this test profile.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Return a quadratic progression and optionally count each evaluation.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if let Some(calls) = &self.calls {
            calls.set(calls.get() + 1);
        }
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let duration = self.duration.as_secs_f64();
        let ratio = elapsed.as_secs_f64() / duration;
        Ok(ProfileSample::new(
            ratio * ratio,
            self.derivatives.then_some(2.0 * ratio / duration),
            self.derivatives.then_some(2.0 / (duration * duration)),
            None,
        ))
    }
}

#[derive(Debug)]
struct CustomUnitCurve {
    axes: AxisSpace,
    length: PathLength,
}

impl Path for CustomUnitCurve {
    /**
     * Borrow the configured custom-unit axis space.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.axes
    }

    /**
     * Expose certified custom-unit arc-length derivatives.
     */
    fn arc_length_path(&self) -> Option<&dyn ArcLengthPath> {
        Some(self)
    }

    /**
     * Interpolate the sole coordinate into the caller's checked buffer.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        if !(0.0..=1.0).contains(&progress) {
            return Err(MotionError::InvalidProgress(progress));
        }
        if output.len() != 1 {
            return Err(MotionError::OutputDimension {
                expected: 1,
                actual: output.len(),
            });
        }
        output[0] = 10.0 * progress;
        Ok(())
    }
}

impl ArcLengthPath for CustomUnitCurve {
    /**
     * Return the certified path length in its application-defined unit.
     */
    fn length(&self) -> PathLength {
        self.length.clone()
    }

    /**
     * Return constant first derivative and zero higher curvature.
     */
    fn derivatives(&self, _progress: Scalar, axis: usize) -> Result<PathDerivatives, MotionError> {
        if axis != 0 {
            return Err(MotionError::Axis(boundless_core::AxisError::InvalidAxisId(
                axis,
            )));
        }
        Ok(PathDerivatives {
            first: 10.0,
            second: 0.0,
            third: Some(0.0),
        })
    }

    /**
     * Return exact global derivative bounds for the linear test curve.
     */
    fn bounds(&self, axis: usize) -> Result<DerivativeBounds, MotionError> {
        if axis != 0 {
            return Err(MotionError::Axis(boundless_core::AxisError::InvalidAxisId(
                axis,
            )));
        }
        Ok(DerivativeBounds {
            first: 10.0,
            second: 0.0,
        })
    }
}

/**
 * Match reusable affine samples to the owned API for signed, stationary, and endpoint cases.
 */
#[test]
fn reusable_affine_sampling_matches_owned_samples_and_reuses_storage() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let path = boundless_core::LinearPath::new(
        axes.position([8.0, -3.0, 4.0]).unwrap(),
        axes.position([-4.0, -3.0, 16.0]).unwrap(),
    )
    .unwrap();
    let duration = Duration::from_secs(2);
    let movement = TimedMovement::with_profile(
        path,
        QuadraticProfile {
            duration,
            calls: None,
            derivatives: true,
        },
    )
    .unwrap();
    let mut buffer = boundless_core::MovementBuffer::new(&axes).unwrap();

    for elapsed in [Duration::ZERO, Duration::from_secs(1), duration] {
        let owned = movement.sample_at(elapsed).unwrap();
        let profile = movement.sample_into(elapsed, &mut buffer, true).unwrap();
        assert_eq!(profile, *owned.profile_sample());
        assert_eq!(buffer.position(), owned.position());
        assert_eq!(buffer.commanded_velocity(), owned.commanded_velocity());
        assert_eq!(buffer.position().axis_space(), &axes);
    }

    let position_storage = buffer.position().as_slice().as_ptr();
    let velocity_storage = buffer
        .commanded_velocity()
        .unwrap()
        .axis_velocities()
        .as_ptr();
    movement
        .sample_into(Duration::from_millis(750), &mut buffer, true)
        .unwrap();
    assert_eq!(buffer.position().as_slice().as_ptr(), position_storage);
    assert_eq!(
        buffer
            .commanded_velocity()
            .unwrap()
            .axis_velocities()
            .as_ptr(),
        velocity_storage
    );
    assert_eq!(
        buffer.commanded_velocity().unwrap().axis_velocities(),
        [Some(-4.5), Some(0.0), Some(4.5)]
    );
}

/**
 * Preserve custom path velocity units and share prepared custom-unit storage between samples.
 */
#[test]
fn reusable_sampling_preserves_custom_path_velocity_units() {
    let axes = AxisSpace::builder()
        .generic("Encoder", "pulse")
        .build()
        .unwrap();
    let unit = AxisUnit::custom("feed_unit").unwrap();
    let curve = CustomUnitCurve {
        axes: axes.clone(),
        length: PathLength::new(10.0, unit.clone()).unwrap(),
    };
    let duration = Duration::from_secs(2);
    let movement = TimedMovement::with_profile(
        curve,
        QuadraticProfile {
            duration,
            calls: None,
            derivatives: true,
        },
    )
    .unwrap();
    let mut buffer = boundless_core::MovementBuffer::new(&axes).unwrap();
    movement
        .sample_into(Duration::from_secs(1), &mut buffer, true)
        .unwrap();
    let velocity = buffer.commanded_velocity().unwrap();
    assert_eq!(velocity.axis_velocities(), [Some(5.0)]);
    assert_eq!(velocity.path_velocity().unwrap().value(), 5.0);
    assert_eq!(velocity.path_velocity().unwrap().unit(), &unit);
    let unit_storage = velocity.path_velocity().unwrap().unit() as *const AxisUnit;
    movement
        .sample_into(Duration::from_millis(1500), &mut buffer, true)
        .unwrap();
    assert_eq!(
        buffer
            .commanded_velocity()
            .unwrap()
            .path_velocity()
            .unwrap()
            .unit() as *const AxisUnit,
        unit_storage
    );
}

/**
 * Keep the previous valid position hidden behind errors and unavailable derivatives.
 */
#[test]
fn reusable_sampling_hides_stale_velocity_and_preserves_position_on_error() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let path = boundless_core::LinearPath::new(
        axes.position([2.0]).unwrap(),
        axes.position([10.0]).unwrap(),
    )
    .unwrap();
    let duration = Duration::from_secs(2);
    let movement = TimedMovement::with_profile(
        path,
        QuadraticProfile {
            duration,
            calls: None,
            derivatives: true,
        },
    )
    .unwrap();
    let mut buffer = boundless_core::MovementBuffer::new(&axes).unwrap();
    movement
        .sample_into(Duration::from_secs(1), &mut buffer, true)
        .unwrap();
    let valid_position = buffer.position().clone();
    assert!(matches!(
        movement.sample_into(duration + Duration::from_nanos(1), &mut buffer, true),
        Err(MotionError::ElapsedOutOfRange { .. })
    ));
    assert_eq!(buffer.position(), &valid_position);
    assert!(buffer.commanded_velocity().is_none());

    let without_derivatives = TimedMovement::with_profile(
        boundless_core::LinearPath::new(
            axes.position([2.0]).unwrap(),
            axes.position([10.0]).unwrap(),
        )
        .unwrap(),
        QuadraticProfile {
            duration,
            calls: None,
            derivatives: false,
        },
    )
    .unwrap();
    without_derivatives
        .sample_into(Duration::from_secs(1), &mut buffer, true)
        .unwrap();
    assert_eq!(buffer.position().as_slice(), [4.0]);
    assert!(buffer.commanded_velocity().is_none());
}

/**
 * Evaluate the profile once and reject invalid extension samples without committing coordinates.
 */
#[test]
fn reusable_sampling_evaluates_profile_once_and_rejects_bad_geometry_transactionally() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let calls = Rc::new(Cell::new(0));
    let duration = Duration::from_secs(2);
    let movement = TimedMovement::with_profile(
        boundless_core::LinearPath::new(
            axes.position([0.0]).unwrap(),
            axes.position([10.0]).unwrap(),
        )
        .unwrap(),
        QuadraticProfile {
            duration,
            calls: Some(calls.clone()),
            derivatives: true,
        },
    )
    .unwrap();
    calls.set(0);
    let mut buffer = boundless_core::MovementBuffer::new(&axes).unwrap();
    movement
        .sample_into(Duration::from_secs(1), &mut buffer, true)
        .unwrap();
    assert_eq!(calls.get(), 1);

    let incompatible = AxisSpace::builder().rotary("X").build().unwrap();
    let mut wrong_buffer = boundless_core::MovementBuffer::new(&incompatible).unwrap();
    assert!(matches!(
        movement.sample_into(Duration::from_secs(1), &mut wrong_buffer, true),
        Err(MotionError::IncompatibleAxisSpace)
    ));
}
