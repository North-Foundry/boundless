use std::time::Duration;

use boundless_core::{
    ArcLengthPath, AxisSpace, AxisUnit, CursorBoundary, Geometry, LinearPath, MetricError,
    MotionError, MotionProfile, Path, PathDerivatives, PathLength, PathMetric, ProfileError,
    ProfileSample, TimedMovement, Trajectory, TrajectoryCursor, euclidean_linear_length,
};
use boundless_math::Scalar;

/**
 * Make the two-axis Cartesian space used by the quarter-circle fixtures.
 */
fn xy() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
}

/**
 * A quarter-circle whose parameter is normalized physical arc length.
 */
#[derive(Debug)]
struct QuarterCircle {
    space: AxisSpace,
    radius: Scalar,
}

impl Path for QuarterCircle {
    /**
     * Expose the certified differential geometry to physical diagnostics.
     */
    fn arc_length_path(&self) -> Option<&dyn ArcLengthPath> {
        Some(self)
    }

    /**
     * Return the two-axis space for the sampled arc.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.space
    }

    /**
     * Sample the exact circular arc at normalized arc length.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        if !(0.0..=1.0).contains(&progress) || output.len() != 2 {
            return Err(MotionError::InvalidProgress(progress));
        }
        if progress == 0.0 {
            output.copy_from_slice(&[self.radius, 0.0]);
        } else if progress == 1.0 {
            output.copy_from_slice(&[0.0, self.radius]);
        } else {
            let angle = progress * std::f64::consts::FRAC_PI_2;
            output[0] = self.radius * angle.cos();
            output[1] = self.radius * angle.sin();
        }
        Ok(())
    }
}

impl ArcLengthPath for QuarterCircle {
    /**
     * Return the analytic quarter-circle length in millimeters.
     */
    fn length(&self) -> PathLength {
        PathLength::new(
            self.radius * std::f64::consts::FRAC_PI_2,
            AxisUnit::Millimeters,
        )
        .unwrap()
    }

    /**
     * Return analytic first and second derivatives with respect to progress.
     */
    fn derivatives(&self, progress: Scalar, axis: usize) -> Result<PathDerivatives, MotionError> {
        let angle = progress * std::f64::consts::FRAC_PI_2;
        let length = self.length().value();
        let (first, second) = match axis {
            0 => (
                -length * angle.sin(),
                -length * std::f64::consts::FRAC_PI_2 * angle.cos(),
            ),
            1 => (
                length * angle.cos(),
                -length * std::f64::consts::FRAC_PI_2 * angle.sin(),
            ),
            _ => {
                return Err(MotionError::OutputDimension {
                    expected: 2,
                    actual: axis,
                });
            }
        };
        Ok(PathDerivatives {
            first,
            second,
            third: None,
        })
    }

    /**
     * Bound both derivatives over the whole quarter-circle interval.
     */
    fn bounds(&self, axis: usize) -> Result<boundless_core::DerivativeBounds, MotionError> {
        if axis >= 2 {
            return Err(MotionError::OutputDimension {
                expected: 2,
                actual: axis,
            });
        }
        let length = self.length().value();
        Ok(boundless_core::DerivativeBounds {
            first: length,
            second: length * std::f64::consts::FRAC_PI_2,
        })
    }
}

/**
 * Temporal profile with fixed, optionally available normalized derivatives.
 */
struct Profile {
    velocity: Option<Scalar>,
    acceleration: Option<Scalar>,
}

impl MotionProfile for Profile {
    /**
     * Use a two-second interval for convenient exact interior sampling.
     */
    fn duration(&self) -> Duration {
        Duration::from_secs(2)
    }

    /**
     * Return normalized progress and the configured derivative availability.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        let progress = elapsed.as_secs_f64() / self.duration().as_secs_f64();
        Ok(ProfileSample::new(
            progress,
            self.velocity,
            self.acceleration,
            None,
        ))
    }
}

/**
 * Metric supporting the test curve and standard Euclidean line segments.
 */
struct CurveMetric;

impl PathMetric for CurveMetric {
    /**
     * Measure straight segments with the core Cartesian metric.
     */
    fn linear_length(
        &self,
        start: &boundless_core::Position,
        target: &boundless_core::Position,
    ) -> Result<PathLength, MetricError> {
        euclidean_linear_length(start, target)
    }

    /**
     * Accept certified curves and preserve their normalized arc-length scale.
     */
    fn curve_length(&self, path: &dyn ArcLengthPath) -> Result<PathLength, MetricError> {
        Ok(path.length())
    }
}

/**
 * Sampling-only nonlinear path used to verify diagnostics stay unavailable.
 */
struct SamplingOnly(QuarterCircle);

impl Path for SamplingOnly {
    /**
     * Reuse the quarter-circle axis definitions.
     */
    fn axis_space(&self) -> &AxisSpace {
        self.0.axis_space()
    }

    /**
     * Reuse its curved sample while withholding differential capabilities.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        self.0.sample(progress, output)
    }
}

/**
 * Verify the physical velocity and acceleration chain rule on a curved path.
 */
#[test]
fn timed_curve_diagnostics_apply_the_analytical_chain_rule() {
    let path = QuarterCircle {
        space: xy(),
        radius: 2.0,
    };
    let movement = TimedMovement::with_profile(
        path,
        Profile {
            velocity: Some(2.0),
            acceleration: Some(3.0),
        },
    )
    .unwrap();
    let velocity = movement
        .commanded_velocity_at(Duration::from_secs(1))
        .unwrap()
        .unwrap();
    let acceleration = movement
        .axis_acceleration_at(Duration::from_secs(1))
        .unwrap()
        .unwrap();
    let component = std::f64::consts::PI / std::f64::consts::SQRT_2;
    let curvature = component * std::f64::consts::FRAC_PI_2;
    let expected_velocity = [-2.0 * component, 2.0 * component];
    for (actual, expected) in velocity.axis_velocities().iter().zip(expected_velocity) {
        assert!((actual.unwrap() - expected).abs() < 1e-12);
    }
    let expected_acceleration = [
        -4.0 * curvature - 3.0 * component,
        -4.0 * curvature + 3.0 * component,
    ];
    for (actual, expected) in acceleration.iter().zip(expected_acceleration) {
        assert!((actual - expected).abs() < 1e-12);
    }
}

/**
 * Verify missing profile derivatives and sampling-only nonlinear paths do not
 * produce invented physical diagnostics.
 */
#[test]
fn timed_diagnostics_remain_unavailable_without_required_derivatives() {
    let movement = TimedMovement::with_profile(
        QuarterCircle {
            space: xy(),
            radius: 1.0,
        },
        Profile {
            velocity: None,
            acceleration: Some(1.0),
        },
    )
    .unwrap();
    assert!(
        movement
            .commanded_velocity_at(Duration::from_secs(1))
            .unwrap()
            .is_none()
    );
    assert!(
        movement
            .axis_acceleration_at(Duration::from_secs(1))
            .unwrap()
            .is_none()
    );

    let no_acceleration = TimedMovement::with_profile(
        QuarterCircle {
            space: xy(),
            radius: 1.0,
        },
        Profile {
            velocity: Some(1.0),
            acceleration: None,
        },
    )
    .unwrap();
    assert!(
        no_acceleration
            .commanded_velocity_at(Duration::from_secs(1))
            .unwrap()
            .is_some()
    );
    assert!(
        no_acceleration
            .axis_acceleration_at(Duration::from_secs(1))
            .unwrap()
            .is_none()
    );

    let sampled = TimedMovement::with_profile(
        SamplingOnly(QuarterCircle {
            space: xy(),
            radius: 1.0,
        }),
        Profile {
            velocity: Some(1.0),
            acceleration: Some(0.0),
        },
    )
    .unwrap();
    assert!(
        sampled
            .commanded_velocity_at(Duration::from_secs(1))
            .unwrap()
            .is_none()
    );
    assert!(
        sampled
            .axis_acceleration_at(Duration::from_secs(1))
            .unwrap()
            .is_none()
    );
}

/**
 * Verify curve metric measurement, nonlinear sampling and exact forward joint
 * ownership at a cursor boundary.
 */
#[test]
fn trajectory_cursor_samples_curves_and_assigns_exact_joint_forward() {
    let curve = Geometry::from_curve(QuarterCircle {
        space: xy(),
        radius: 1.0,
    })
    .unwrap();
    let line = LinearPath::new(
        xy().position([0.0, 1.0]).unwrap(),
        xy().position([0.0, 2.0]).unwrap(),
    )
    .unwrap();
    let mut builder = Trajectory::builder(CurveMetric);
    builder.push(curve).unwrap().push(line).unwrap();
    let trajectory = builder.build().unwrap();
    let curve_length = std::f64::consts::FRAC_PI_2;
    assert_eq!(trajectory.segments()[0].length().value(), curve_length);

    let mut cursor = TrajectoryCursor::new(trajectory);
    let midpoint = cursor
        .advance(
            curve_length,
            &AxisUnit::Millimeters,
            Duration::from_millis(500),
        )
        .unwrap();
    for &coordinate in midpoint.position().as_slice() {
        assert!((coordinate - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-14);
    }
    let step = cursor
        .advance(
            curve_length,
            &AxisUnit::Millimeters,
            Duration::from_millis(500),
        )
        .unwrap();
    assert_eq!(step.position().as_slice(), [0.0, 1.0]);
    assert_eq!(cursor.active_segment(), 1);
    assert_eq!(step.boundary(), Some(CursorBoundary::Segment(1)));
}
