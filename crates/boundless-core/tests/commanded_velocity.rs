use std::time::Duration;

use boundless_core::{
    AxisSpace, AxisUnit, FeedRate, LinearPath, MotionError, MotionPlanner, Path, TimedMovement,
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
