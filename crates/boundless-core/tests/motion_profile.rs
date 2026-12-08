use std::{cell::Cell, rc::Rc, time::Duration};

use boundless_core::*;
use boundless_math::Scalar;

/**
 * A nonlinear profile supplied only through the public temporal contract.
 */
struct QuadraticProfile {
    duration: Duration,
}

impl MotionProfile for QuadraticProfile {
    /**
     * Return the configured finite duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Evaluate normalized progress as the square of normalized time.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let time = elapsed.as_secs_f64();
        let total = self.duration.as_secs_f64();
        Ok(ProfileSample::new(
            (time / total).powi(2),
            Some(2.0 * time / (total * total)),
            Some(2.0 / (total * total)),
            Some(0.0),
        ))
    }
}

/**
 * A profile whose endpoint or interior value can be deliberately corrupted.
 */
struct ScriptedProfile {
    duration: Duration,
    initial: Scalar,
    final_progress: Scalar,
    interior: Scalar,
}

impl MotionProfile for ScriptedProfile {
    /**
     * Return the scripted duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Return scripted endpoint and interior progress values.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        let progress = if elapsed.is_zero() {
            self.initial
        } else if elapsed == self.duration {
            self.final_progress
        } else {
            self.interior
        };
        Ok(ProfileSample::new(
            progress,
            Some(1.0),
            Some(0.0),
            Some(0.0),
        ))
    }
}

/**
 * A profile that exposes an infinite velocity derivative.
 */
struct InfiniteDerivativeProfile;

impl MotionProfile for InfiniteDerivativeProfile {
    /**
     * Return a one-second duration.
     */
    fn duration(&self) -> Duration {
        Duration::from_secs(1)
    }

    /**
     * Report valid progress with a non-finite derivative.
     */
    fn sample(&self, _: Duration) -> Result<ProfileSample, ProfileError> {
        Ok(ProfileSample::new(
            0.5,
            Some(Scalar::INFINITY),
            Some(0.0),
            Some(0.0),
        ))
    }
}

/**
 * Build the shared one-axis test path.
 */
fn path() -> LinearPath {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    LinearPath::new(
        axes.position([0.0]).unwrap(),
        axes.position([10.0]).unwrap(),
    )
    .unwrap()
}

/**
 * Compose a custom profile with affine geometry without assuming uniform time.
 */
#[test]
fn composes_an_external_profile_with_geometry() {
    let movement = TimedMovement::with_profile(
        path(),
        QuadraticProfile {
            duration: Duration::from_secs(2),
        },
    )
    .unwrap();
    assert_eq!(movement.duration(), Duration::from_secs(2));
    assert_eq!(
        movement.timing(),
        MotionTiming::Duration(Duration::from_secs(2))
    );
    assert!(!movement.has_uniform_progress());
    assert!(movement.commanded_velocity().is_none());
    assert_eq!(movement.progress_at(Duration::from_secs(1)).unwrap(), 0.25);
    assert_eq!(
        movement
            .position_at(Duration::from_secs(1))
            .unwrap()
            .as_slice(),
        [2.5]
    );
    assert_eq!(
        movement
            .position_at(Duration::from_secs(2))
            .unwrap()
            .as_slice(),
        [10.0]
    );

    let sample = movement.profile_sample_at(Duration::from_secs(1)).unwrap();
    assert_eq!(sample.velocity(), Some(0.5));
    assert_eq!(sample.acceleration(), Some(0.5));
    let velocity = movement
        .commanded_velocity_at(Duration::from_secs(1))
        .unwrap()
        .unwrap();
    assert_eq!(velocity.axis_velocities(), [Some(5.0)]);
    assert!(matches!(
        movement.profile_sample_at(Duration::from_secs(3)),
        Err(MotionError::ElapsedOutOfRange { .. })
    ));
}

/**
 * Keep legacy timed movements on uniform progression and constant diagnostics.
 */
#[test]
fn legacy_construction_remains_uniform() {
    let movement = TimedMovement::new(path(), Duration::from_secs(2)).unwrap();
    assert!(movement.has_uniform_progress());
    assert_eq!(movement.progress_at(Duration::from_secs(1)).unwrap(), 0.5);
    assert_eq!(
        movement.commanded_velocity().unwrap().axis_velocities(),
        [Some(5.0)]
    );
    assert_eq!(
        movement
            .commanded_velocity_at(Duration::from_secs(1))
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [Some(5.0)]
    );
}

/**
 * Reject endpoint, range, and derivative violations at composition time.
 */
#[test]
fn rejects_invalid_profiles_at_composition() {
    let duration = Duration::from_secs(1);
    let cases = [
        (
            ScriptedProfile {
                duration: Duration::ZERO,
                initial: 0.0,
                final_progress: 1.0,
                interior: 0.5,
            },
            "zero duration",
        ),
        (
            ScriptedProfile {
                duration,
                initial: 0.1,
                final_progress: 1.0,
                interior: 0.5,
            },
            "initial",
        ),
        (
            ScriptedProfile {
                duration,
                initial: 0.0,
                final_progress: 0.9,
                interior: 0.5,
            },
            "final",
        ),
        (
            ScriptedProfile {
                duration,
                initial: Scalar::NAN,
                final_progress: 1.0,
                interior: 0.5,
            },
            "non-finite progress",
        ),
        (
            ScriptedProfile {
                duration,
                initial: 1.5,
                final_progress: 1.0,
                interior: 0.5,
            },
            "progress range",
        ),
    ];
    for (profile, label) in cases {
        let error = TimedMovement::with_profile(path(), profile).err().unwrap();
        match label {
            "zero duration" => assert!(matches!(
                error,
                MotionError::Profile(ProfileError::ZeroDuration)
            )),
            "initial" => assert!(matches!(
                error,
                MotionError::Profile(ProfileError::InvalidInitialProgress(_))
            )),
            "final" => assert!(matches!(
                error,
                MotionError::Profile(ProfileError::InvalidFinalProgress(_))
            )),
            "non-finite progress" => assert!(matches!(
                error,
                MotionError::Profile(ProfileError::NonFiniteProgress(_))
            )),
            _ => assert!(matches!(
                error,
                MotionError::Profile(ProfileError::ProgressOutOfRange(_))
            )),
        }
    }
    assert!(matches!(
        TimedMovement::with_profile(path(), InfiniteDerivativeProfile),
        Err(MotionError::Profile(ProfileError::NonFiniteDerivative(_)))
    ));
}

/**
 * Validate each sampled profile value during execution, not only endpoints.
 */
#[test]
fn validates_interior_samples_during_execution() {
    let movement = TimedMovement::with_profile(
        path(),
        ScriptedProfile {
            duration: Duration::from_secs(2),
            initial: 0.0,
            final_progress: 1.0,
            interior: Scalar::NAN,
        },
    )
    .unwrap();
    assert!(matches!(
        movement.position_at(Duration::from_secs(1)),
        Err(MotionError::Profile(ProfileError::NonFiniteProgress(_)))
    ));
}

/**
 * A deliberately nonlinear path for diagnostics checks.
 */
struct QuadraticPath {
    axis_space: AxisSpace,
}

impl Path for QuadraticPath {
    /**
     * Return the two-axis space for the nonlinear extension.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.axis_space
    }

    /**
     * Write a parabola from the origin to [1, 1].
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(self.axis_space(), progress, output)?;
        output[0] = progress;
        output[1] = progress * progress;
        Ok(())
    }
}

/**
 * Do not fabricate physical derivatives for nonlinear geometry.
 */
#[test]
fn nonlinear_geometry_has_unavailable_physical_derivatives() {
    let axis_space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let movement = TimedMovement::with_profile(
        QuadraticPath { axis_space },
        QuadraticProfile {
            duration: Duration::from_secs(2),
        },
    )
    .unwrap();
    assert!(movement.commanded_velocity().is_none());
    assert!(
        movement
            .commanded_velocity_at(Duration::from_secs(1))
            .unwrap()
            .is_none()
    );
}

/**
 * A local Euclidean metric for cursor regression coverage.
 */
struct EuclideanMetric;

impl PathMetric for EuclideanMetric {
    /**
     * Measure endpoints with the shared core Euclidean calculation.
     */
    fn linear_length(
        &self,
        start: &Position,
        target: &Position,
    ) -> Result<PathLength, MetricError> {
        euclidean_linear_length(start, target)
    }
}

/**
 * Keep geometric cursors distance-based when a timed movement uses a profile.
 */
#[test]
fn geometric_cursors_ignore_temporal_profiles() {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    let path = LinearPath::new(
        axes.position([0.0]).unwrap(),
        axes.position([10.0]).unwrap(),
    )
    .unwrap();
    let mut cursor = PathCursor::new(path.clone(), EuclideanMetric).unwrap();
    let step = cursor
        .advance(2.0, &AxisUnit::Millimeters, Duration::from_secs(1))
        .unwrap();
    assert_eq!(step.position().as_slice(), [2.0]);
    assert_eq!(cursor.distance(), 2.0);

    let movement = TimedMovement::with_profile(
        path,
        QuadraticProfile {
            duration: Duration::from_secs(2),
        },
    )
    .unwrap();
    assert_eq!(
        movement
            .position_at(Duration::from_secs(1))
            .unwrap()
            .as_slice(),
        [2.5]
    );
    assert_eq!(cursor.distance(), 2.0);
}

/**
 * A finite forward profile that reports a negative normalized velocity.
 */
struct NegativeVelocityProfile;

impl MotionProfile for NegativeVelocityProfile {
    /**
     * Return a one-second duration.
     */
    fn duration(&self) -> Duration {
        Duration::from_secs(1)
    }

    /**
     * Report valid progress but a negative normalized velocity.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        let progress = elapsed.as_secs_f64();
        Ok(ProfileSample::new(
            progress,
            Some(-0.1),
            Some(0.0),
            Some(0.0),
        ))
    }
}

/**
 * Reject negative finite normalized velocity while leaving physical axis
 * velocity signed.
 */
#[test]
fn rejects_negative_normalized_velocity() {
    assert!(matches!(
        TimedMovement::with_profile(path(), NegativeVelocityProfile),
        Err(MotionError::Profile(ProfileError::NegativeVelocity(
            value
        ))) if value == -0.1
    ));
}

/**
 * A profile whose final progress can change after composition.
 */
struct DriftingEndpointProfile {
    duration: Duration,
    final_progress: Rc<Cell<Scalar>>,
}

impl MotionProfile for DriftingEndpointProfile {
    /**
     * Return the configured duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Read the mutable final endpoint value at full duration.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        let progress = if elapsed.is_zero() {
            0.0
        } else if elapsed == self.duration {
            self.final_progress.get()
        } else {
            0.5
        };
        Ok(ProfileSample::new(
            progress,
            Some(self.duration.as_secs_f64().recip()),
            Some(0.0),
            Some(0.0),
        ))
    }
}

/**
 * Report an invalid endpoint sample instead of concealing it with cached
 * geometric endpoints.
 */
#[test]
fn validates_endpoint_samples_during_execution() {
    let final_progress = Rc::new(Cell::new(1.0));
    let movement = TimedMovement::with_profile(
        path(),
        DriftingEndpointProfile {
            duration: Duration::from_secs(2),
            final_progress: final_progress.clone(),
        },
    )
    .unwrap();
    final_progress.set(0.9);
    assert!(matches!(
        movement.progress_at(movement.duration()),
        Err(MotionError::Profile(ProfileError::InvalidFinalProgress(value)))
            if value == 0.9
    ));
    let mut output = [0.0];
    assert!(matches!(
        movement.sample(movement.duration(), &mut output),
        Err(MotionError::Profile(ProfileError::InvalidFinalProgress(_)))
    ));
    assert_eq!(output, [0.0]);
    assert!(matches!(
        movement.sample_at(movement.duration()),
        Err(MotionError::Profile(ProfileError::InvalidFinalProgress(_)))
    ));
}
