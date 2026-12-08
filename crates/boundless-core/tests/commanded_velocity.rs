use std::time::Duration;

use boundless_core::{
    AxisSpace, AxisUnit, FeedRate, LinearPath, MotionError, MotionPlanner, MotionProfile, Path,
    ProfileError, ProfileSample, TimedMovement,
};

/**
 * Use the executable duration after feed quantization. Components remain signed
 * and stationary axes keep a real zero.
 */
#[test]
fn computes_effective_trajectory_and_axis_velocities() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let movement = MotionPlanner::new()
        .plan_linear(
            axes.position([0.0; 3]).unwrap(),
            axes.position([10.0, -10.0, 0.0]).unwrap(),
            FeedRate::millimeters_per_minute(600.0).unwrap(),
        )
        .unwrap();
    let velocity = movement.commanded_velocity().unwrap();
    assert_eq!(movement.duration().as_nanos(), 1_414_213_563);
    let components = velocity.axis_velocities();
    assert!((components[0].unwrap() - 7.071_067_808_730_95).abs() < 1e-10);
    assert!((components[1].unwrap() + 7.071_067_808_730_95).abs() < 1e-10);
    assert_eq!(components[2], Some(0.0));
    let path = velocity.path_velocity().unwrap();
    assert!((path.value() - 9.999_999_995_567_113).abs() < 1e-10);
    assert!(path.value() < 10.0);
    assert_eq!(path.unit(), &AxisUnit::Millimeters);
}

/**
 * Direct construction with a boxed built-in path retains angular diagnostics.
 */
#[test]
fn boxed_linear_movements_report_angular_kinematics() {
    let axes = AxisSpace::builder()
        .rotary("A")
        .rotary("C")
        .build()
        .unwrap();
    let path = LinearPath::new(
        axes.position([0.0, 0.0]).unwrap(),
        axes.position([-30.0, 40.0]).unwrap(),
    )
    .unwrap();
    let movement = TimedMovement::from_boxed(Box::new(path), Duration::from_secs(2)).unwrap();
    let velocity = movement.commanded_velocity().unwrap();
    assert_eq!(velocity.axis_velocities(), &[Some(-15.0), Some(20.0)]);
    let path = velocity.path_velocity().unwrap();
    assert_eq!((path.value(), path.unit()), (25.0, &AxisUnit::Degrees));
}

/**
 * Report stationary velocities and keep mixed coordinate velocities independent.
 */
#[test]
fn stationary_and_mixed_spaces_preserve_meaningful_axis_values() {
    let xy = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let position = xy.position([1.0, 2.0]).unwrap();
    let stationary = MotionPlanner::new()
        .plan_linear(position.clone(), position, Duration::from_secs(1))
        .unwrap();
    let velocity = stationary.commanded_velocity().unwrap();
    assert_eq!(velocity.axis_velocities(), &[Some(0.0), Some(0.0)]);
    assert_eq!(velocity.path_velocity().unwrap().value(), 0.0);

    let mixed = AxisSpace::builder()
        .linear("X")
        .rotary("A")
        .generic("W", "counts")
        .build()
        .unwrap();
    let movement = MotionPlanner::new()
        .plan_linear(
            mixed.position([0.0; 3]).unwrap(),
            mixed.position([2.0, -20.0, 4.0]).unwrap(),
            Duration::from_secs(2),
        )
        .unwrap();
    let velocity = movement.commanded_velocity().unwrap();
    assert_eq!(
        velocity.axis_velocities(),
        &[Some(1.0), Some(-10.0), Some(2.0)]
    );
    assert!(velocity.path_velocity().is_none());
}

/**
 * Scale extreme opposite-sign endpoints when raw displacement overflows, and
 * keep motion valid when a diagnostic itself overflows or rounds to zero.
 */
#[test]
fn finite_interpolation_survives_unrepresentable_diagnostics() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let path = LinearPath::new(
        axes.position([-f64::MAX, 1.0]).unwrap(),
        axes.position([f64::MAX, 1.0]).unwrap(),
    )
    .unwrap();
    let fast = TimedMovement::new(path.clone(), Duration::from_secs(1)).unwrap();
    let slower = TimedMovement::new(path, Duration::from_secs(2)).unwrap();
    assert_eq!(
        fast.commanded_velocity().unwrap().axis_velocities(),
        &[None, Some(0.0)]
    );
    assert_eq!(
        slower.commanded_velocity().unwrap().axis_velocities(),
        &[Some(f64::MAX), Some(0.0)]
    );
    assert!(
        slower
            .commanded_velocity()
            .unwrap()
            .path_velocity()
            .is_none()
    );
    assert_eq!(
        fast.position_at(Duration::from_millis(500))
            .unwrap()
            .as_slice(),
        &[0.0, 1.0]
    );

    let edge_path = LinearPath::new(
        axes.position([-f64::MAX, 0.0]).unwrap(),
        axes.position([f64::MAX / 2.0, 0.0]).unwrap(),
    )
    .unwrap();
    let edge = TimedMovement::new(edge_path, Duration::from_millis(1500)).unwrap();
    assert_eq!(
        edge.commanded_velocity().unwrap().axis_velocities(),
        &[Some(f64::MAX), Some(0.0)]
    );

    let origin = axes.position([0.0; 2]).unwrap();
    for (target, duration) in [
        (f64::MAX, Duration::from_nanos(1)),
        (f64::from_bits(1), Duration::from_secs(3)),
    ] {
        let movement = MotionPlanner::new()
            .plan_linear(
                origin.clone(),
                axes.position([target, 0.0]).unwrap(),
                duration,
            )
            .unwrap();
        let velocity = movement.commanded_velocity().unwrap();
        assert_eq!(velocity.axis_velocities(), &[None, Some(0.0)]);
        assert!(velocity.path_velocity().is_none());
        assert_eq!(
            movement
                .commanded_velocity_at(duration / 2)
                .unwrap()
                .as_ref(),
            Some(velocity)
        );
    }
}

struct QuadraticPath(AxisSpace);

impl Path for QuadraticPath {
    /**
     * Borrow the configured coordinate space.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.0
    }

    /**
     * Map parameter progress to a nonlinear position law.
     */
    fn sample(&self, progress: f64, output: &mut [f64]) -> Result<(), MotionError> {
        output[0] = progress * progress;
        Ok(())
    }
}

/**
 * Leave diagnostics unavailable for an external path that supplies no capability.
 */
#[test]
fn custom_geometry_is_never_assumed_to_be_linear() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let movement = TimedMovement::new(QuadraticPath(axes), Duration::from_secs(2)).unwrap();
    assert!(movement.commanded_velocity().is_none());
    assert!(movement.path_length().is_none());
    assert_eq!(
        movement
            .position_at(Duration::from_secs(1))
            .unwrap()
            .as_slice(),
        &[0.25]
    );
}

/**
 * Validate externally supplied signed velocity values and reject non-finite diagnostics.
 */
#[test]
fn commanded_velocity_constructors_validate_values() {
    use boundless_core::{CommandedVelocity, CommandedVelocityError, PathVelocity};

    let path = PathVelocity::new(-2.5, AxisUnit::Millimeters).unwrap();
    let velocity = CommandedVelocity::new([Some(1.0), None, Some(-3.0)], Some(path)).unwrap();
    assert_eq!(velocity.axis_velocities(), &[Some(1.0), None, Some(-3.0)]);
    assert_eq!(velocity.path_velocity().unwrap().value(), -2.5);
    assert!(matches!(
        CommandedVelocity::new([Some(f64::INFINITY)], None),
        Err(CommandedVelocityError::NonFiniteAxisVelocity { index: 0 })
    ));
    assert_eq!(
        PathVelocity::new(f64::NAN, AxisUnit::Degrees).unwrap_err(),
        CommandedVelocityError::NonFinitePathVelocity
    );
    assert!(PathVelocity::new(1.0, AxisUnit::Custom(String::new())).is_err());
}

/**
 * Keep uniform constant diagnostics identical to instantaneous affine values,
 * including opposite-sign endpoints whose raw displacement overflows.
 */
#[test]
fn instantaneous_velocity_matches_robust_uniform_diagnostics() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let path = LinearPath::new(
        axes.position([-f64::MAX, 1.0]).unwrap(),
        axes.position([f64::MAX, 1.0]).unwrap(),
    )
    .unwrap();
    let slower = TimedMovement::new(path.clone(), Duration::from_secs(2)).unwrap();
    let constant = slower.commanded_velocity().unwrap().clone();
    assert_eq!(constant.axis_velocities(), &[Some(f64::MAX), Some(0.0)]);
    for elapsed in [
        Duration::ZERO,
        Duration::from_secs(1),
        Duration::from_secs(2),
    ] {
        assert_eq!(
            slower.commanded_velocity_at(elapsed).unwrap(),
            Some(constant.clone())
        );
    }

    let fast = TimedMovement::new(path, Duration::from_secs(1)).unwrap();
    assert_eq!(
        fast.commanded_velocity_at(Duration::from_secs(1))
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [None, Some(0.0)]
    );
}

/**
 * A profiled profile that starts and ends at zero normalized velocity.
 */
struct EndpointZeroProfile {
    duration: Duration,
}

impl MotionProfile for EndpointZeroProfile {
    /**
     * Return the configured duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Report zero velocity at the endpoints and a uniform interior value.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let progress = elapsed.as_secs_f64() / self.duration.as_secs_f64();
        let velocity = if elapsed.is_zero() || elapsed == self.duration {
            0.0
        } else {
            self.duration.as_secs_f64().recip()
        };
        Ok(ProfileSample::new(
            progress,
            Some(velocity),
            Some(0.0),
            Some(0.0),
        ))
    }
}

/**
 * Report genuine zero at an endpoint whose raw displacement would overflow.
 */
#[test]
fn profiled_endpoint_zero_velocity_is_genuine_zero() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let path = LinearPath::new(
        axes.position([-f64::MAX]).unwrap(),
        axes.position([f64::MAX]).unwrap(),
    )
    .unwrap();
    let movement = TimedMovement::with_profile(
        path,
        EndpointZeroProfile {
            duration: Duration::from_secs(2),
        },
    )
    .unwrap();
    assert_eq!(
        movement
            .commanded_velocity_at(Duration::ZERO)
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [Some(0.0)]
    );
    assert_eq!(
        movement
            .commanded_velocity_at(movement.duration())
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [Some(0.0)]
    );
    assert_eq!(
        movement
            .commanded_velocity_at(Duration::from_secs(1))
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [Some(f64::MAX)]
    );
}

/**
 * Verify ordinary uniform values agree across signed, stationary, rotary, and
 * mixed-unit coordinates.
 */
#[test]
fn uniform_and_instantaneous_diagnostics_agree_for_ordinary_movements() {
    let linear = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let movement = TimedMovement::new(
        LinearPath::new(
            linear.position([0.0; 3]).unwrap(),
            linear.position([10.0, -10.0, 0.0]).unwrap(),
        )
        .unwrap(),
        Duration::from_secs(2),
    )
    .unwrap();
    let constant = movement.commanded_velocity().unwrap();
    for elapsed in [Duration::from_millis(1), Duration::from_secs(1)] {
        assert_eq!(
            movement.commanded_velocity_at(elapsed).unwrap().unwrap(),
            *constant
        );
    }

    let rotary = AxisSpace::builder()
        .rotary("A")
        .rotary("C")
        .build()
        .unwrap();
    let movement = TimedMovement::new(
        LinearPath::new(
            rotary.position([0.0, 0.0]).unwrap(),
            rotary.position([-30.0, 40.0]).unwrap(),
        )
        .unwrap(),
        Duration::from_secs(2),
    )
    .unwrap();
    assert_eq!(
        movement
            .commanded_velocity_at(Duration::from_secs(1))
            .unwrap()
            .unwrap(),
        *movement.commanded_velocity().unwrap()
    );
}
