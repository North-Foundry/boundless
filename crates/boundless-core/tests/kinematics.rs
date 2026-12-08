use boundless_core::*;
use boundless_math::Scalar;

/**
 * Build a two-axis linear space used by the projection cases.
 */
fn axes() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
}

/**
 * Configure the limits from the required projection example.
 */
fn required_limits(space: &AxisSpace) -> AxisKinematicLimits {
    AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(100.0)
                .unwrap()
                .with_acceleration(1000.0)
                .unwrap()
                .with_deceleration(1000.0)
                .unwrap(),
        )
        .axis(
            "Y",
            AxisKinematicLimit::default()
                .with_velocity(50.0)
                .unwrap()
                .with_acceleration(500.0)
                .unwrap()
                .with_deceleration(500.0)
                .unwrap(),
        )
        .build()
        .unwrap()
}

/**
 * Verify the required limiting-axis projection.
 */
#[test]
fn projects_required_velocity_and_acceleration() {
    let space = axes();
    let projected = project_linear_constraints(
        &space.position([0.0, 0.0]).unwrap(),
        &space.position([100.0, 10.0]).unwrap(),
        &required_limits(&space),
    )
    .unwrap();
    assert_eq!(projected.max_velocity(), Some(1.0));
    assert_eq!(projected.max_acceleration(), Some(10.0));
    assert_eq!(projected.max_deceleration(), Some(10.0));
    assert_eq!(projected.max_jerk(), None);
}

/**
 * Verify equal displacements use the lower absolute machine limits.
 */
#[test]
fn equal_displacements_use_lower_limits() {
    let space = axes();
    let projected = project_linear_constraints(
        &space.position([0.0, 0.0]).unwrap(),
        &space.position([100.0, 100.0]).unwrap(),
        &required_limits(&space),
    )
    .unwrap();
    assert_eq!(projected.max_velocity(), Some(0.5));
    assert_eq!(projected.max_acceleration(), Some(5.0));
    assert_eq!(projected.max_deceleration(), Some(5.0));
}

/**
 * Ignore a stationary axis even when its limits are extremely restrictive.
 */
#[test]
fn stationary_axes_do_not_participate() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(100.0)
                .unwrap()
                .with_acceleration(1000.0)
                .unwrap()
                .with_deceleration(1000.0)
                .unwrap(),
        )
        .axis(
            "Z",
            AxisKinematicLimit::default()
                .with_velocity(0.001)
                .unwrap()
                .with_acceleration(0.001)
                .unwrap()
                .with_deceleration(0.001)
                .unwrap(),
        )
        .build()
        .unwrap();
    let projected = project_linear_constraints(
        &space.position([0.0, 0.0, 4.0]).unwrap(),
        &space.position([100.0, 0.0, 4.0]).unwrap(),
        &limits,
    )
    .unwrap();
    assert_eq!(projected.max_velocity(), Some(1.0));
    assert_eq!(projected.max_acceleration(), Some(10.0));
    assert_eq!(projected.max_deceleration(), Some(10.0));
}

/**
 * Project linear and rotary units independently without a mixed metric.
 */
#[test]
fn mixed_coordinate_units_project_independently() {
    let space = AxisSpace::builder()
        .linear("X")
        .rotary("A")
        .build()
        .unwrap();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default().with_velocity(100.0).unwrap(),
        )
        .axis(
            "A",
            AxisKinematicLimit::default().with_velocity(180.0).unwrap(),
        )
        .build()
        .unwrap();
    let projected = project_linear_constraints(
        &space.position([0.0, 0.0]).unwrap(),
        &space.position([100.0, 90.0]).unwrap(),
        &limits,
    )
    .unwrap();
    assert_eq!(projected.max_velocity(), Some(1.0));
    assert_eq!(projected.max_acceleration(), None);
}

/**
 * Use displacement magnitude for negative coordinated movement.
 */
#[test]
fn negative_displacement_uses_magnitude() {
    let space = axes();
    let projected = project_linear_constraints(
        &space.position([0.0, 0.0]).unwrap(),
        &space.position([-100.0, -10.0]).unwrap(),
        &required_limits(&space),
    )
    .unwrap();
    assert_eq!(projected.max_velocity(), Some(1.0));
    assert_eq!(projected.max_acceleration(), Some(10.0));
}

/**
 * Allow different axes to limit velocity and acceleration independently.
 */
#[test]
fn different_axes_limit_different_derivatives() {
    let space = axes();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(100.0)
                .unwrap()
                .with_acceleration(1000.0)
                .unwrap(),
        )
        .axis(
            "Y",
            AxisKinematicLimit::default()
                .with_velocity(50.0)
                .unwrap()
                .with_acceleration(20.0)
                .unwrap(),
        )
        .build()
        .unwrap();
    let projected = project_linear_constraints(
        &space.position([0.0, 0.0]).unwrap(),
        &space.position([100.0, 10.0]).unwrap(),
        &limits,
    )
    .unwrap();
    assert_eq!(projected.max_velocity(), Some(1.0));
    assert_eq!(projected.max_acceleration(), Some(2.0));
    assert_eq!(projected.max_deceleration(), None);
}

/**
 * Leave missing limits absent rather than inventing machine constraints.
 */
#[test]
fn missing_limits_remain_absent() {
    let space = axes();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default().with_velocity(100.0).unwrap(),
        )
        .build()
        .unwrap();
    let projected = project_linear_constraints(
        &space.position([0.0, 0.0]).unwrap(),
        &space.position([100.0, 10.0]).unwrap(),
        &limits,
    )
    .unwrap();
    assert_eq!(projected.max_velocity(), Some(1.0));
    assert_eq!(projected.max_acceleration(), None);
    assert_eq!(projected.max_deceleration(), None);
    assert_eq!(projected.max_jerk(), None);
}

/**
 * Reject incompatible spaces, invalid names, and duplicate entries.
 */
#[test]
fn rejects_invalid_limit_configuration() {
    let space = axes();
    let other = AxisSpace::builder().linear("Z").build().unwrap();
    assert!(matches!(
        project_linear_constraints(
            &space.position([0.0, 0.0]).unwrap(),
            &other.position([1.0]).unwrap(),
            &required_limits(&space),
        ),
        Err(KinematicError::IncompatibleAxisSpace)
    ));
    let incompatible = AxisSpace::builder()
        .rotary("X")
        .rotary("Y")
        .build()
        .unwrap();
    assert!(matches!(
        project_linear_constraints(
            &space.position([0.0, 0.0]).unwrap(),
            &space.position([1.0, 1.0]).unwrap(),
            &required_limits(&incompatible),
        ),
        Err(KinematicError::IncompatibleAxisSpace)
    ));
    assert!(matches!(
        AxisKinematicLimits::builder(space.clone())
            .axis("Z", AxisKinematicLimit::default())
            .build(),
        Err(KinematicError::UnknownAxis(_))
    ));
    assert!(matches!(
        AxisKinematicLimits::builder(space)
            .axis("X", AxisKinematicLimit::default())
            .axis("X", AxisKinematicLimit::default())
            .build(),
        Err(KinematicError::DuplicateAxisName(_))
    ));
}

/**
 * Reject every-stationary movement and invalid configured limits.
 */
#[test]
fn rejects_zero_length_and_invalid_limits() {
    let space = axes();
    assert!(matches!(
        project_linear_constraints(
            &space.position([2.0, 3.0]).unwrap(),
            &space.position([2.0, 3.0]).unwrap(),
            &required_limits(&space),
        ),
        Err(KinematicError::ZeroLength)
    ));
    for value in [0.0, -1.0, Scalar::NAN, Scalar::INFINITY] {
        assert!(matches!(
            AxisKinematicLimit::default().with_velocity(value),
            Err(KinematicError::InvalidLimit { .. })
        ));
    }
    assert!(matches!(
        AxisKinematicLimit::new(Some(1.0), Some(-2.0), None, None),
        Err(KinematicError::InvalidLimit { .. })
    ));
    assert!(matches!(
        ProgressConstraints::new(Some(0.0), None, None, None),
        Err(KinematicError::InvalidLimit { .. })
    ));
}

/**
 * Verify one-axis and six-axis spaces without a dimension-specific primitive.
 */
#[test]
fn supports_arbitrary_axis_counts() {
    let single = AxisSpace::builder().linear("only").build().unwrap();
    let limits = AxisKinematicLimits::builder(single.clone())
        .axis(
            "only",
            AxisKinematicLimit::default()
                .with_velocity(2.0)
                .unwrap()
                .with_acceleration(4.0)
                .unwrap(),
        )
        .build()
        .unwrap();
    let projected = project_linear_constraints(
        &single.position([0.0]).unwrap(),
        &single.position([4.0]).unwrap(),
        &limits,
    )
    .unwrap();
    assert_eq!(projected.max_velocity(), Some(0.5));
    assert_eq!(projected.max_acceleration(), Some(1.0));

    let builder = AxisSpace::builder();
    let names = ["a", "b", "c", "d", "e", "f"];
    let mut space = builder;
    for name in names {
        space = space.linear(name);
    }
    let space = space.build().unwrap();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "f",
            AxisKinematicLimit::default().with_velocity(6.0).unwrap(),
        )
        .build()
        .unwrap();
    let projected = project_linear_constraints(
        &space.position([0.0; 6]).unwrap(),
        &space.position([1.0, 1.0, 1.0, 1.0, 1.0, 6.0]).unwrap(),
        &limits,
    )
    .unwrap();
    assert_eq!(projected.max_velocity(), Some(1.0));
}

/**
 * Reject non-finite displacement and projected constraint results.
 */
#[test]
fn rejects_non_finite_projection_results() {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(Scalar::MAX)
                .unwrap()
                .with_acceleration(Scalar::MAX)
                .unwrap(),
        )
        .build()
        .unwrap();
    assert!(matches!(
        project_linear_constraints(
            &space.position([0.0]).unwrap(),
            &space.position([Scalar::MIN_POSITIVE]).unwrap(),
            &limits,
        ),
        Err(KinematicError::UnrepresentableConstraint { .. })
    ));
    assert!(matches!(
        project_linear_constraints(
            &space.position([-Scalar::MAX]).unwrap(),
            &space.position([Scalar::MAX]).unwrap(),
            &AxisKinematicLimits::unconstrained(space),
        ),
        Err(KinematicError::NumericalFailure { .. })
    ));
}
