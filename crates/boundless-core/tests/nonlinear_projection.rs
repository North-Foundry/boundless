use boundless_core::{
    ArcLengthPath, AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularPath, Path,
    PlanningError, ProfileError, project_nonlinear_constraints,
};

/**
 * Build an analytically bounded 90-degree circular transition in millimeters.
 */
fn quarter_circle() -> CircularPath {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let start = space.position([10.0, 0.0]).unwrap();
    let corner = space.position([0.0, 0.0]).unwrap();
    let end = space.position([0.0, 10.0]).unwrap();
    CircularPath::fillet(&start, &corner, &end, 0.1, 5.0).unwrap()
}

/**
 * Project curved motion against a common asymmetric acceleration budget.
 */
#[test]
fn circular_curvature_consumes_physical_acceleration_budget() {
    let path = quarter_circle();
    let limits = AxisKinematicLimits::builder(path.axis_space().clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_acceleration(12.0)
                .unwrap()
                .with_deceleration(8.0)
                .unwrap(),
        )
        .axis(
            "Y",
            AxisKinematicLimit::default()
                .with_acceleration(20.0)
                .unwrap()
                .with_deceleration(10.0)
                .unwrap(),
        )
        .build()
        .unwrap();

    let constraints = project_nonlinear_constraints(&path, &limits).unwrap();
    let speed = constraints.max_velocity().unwrap();
    let acceleration = constraints.max_acceleration().unwrap();
    let deceleration = constraints.max_deceleration().unwrap();
    assert_eq!(acceleration, deceleration);
    assert!(speed.is_finite() && speed > 0.0);

    for axis in 0..path.axis_space().dimension() {
        let bound = path.bounds(axis).unwrap();
        assert!(bound.second * speed * speed + bound.first * acceleration <= 8.0);
        assert!(bound.second * speed * speed + bound.first * deceleration <= 8.0);
    }
}

/**
 * Leave every normalized derivative limit absent for unconstrained axes.
 */
#[test]
fn missing_axis_limits_remain_unconfigured() {
    let path = quarter_circle();
    let limits = AxisKinematicLimits::unconstrained(path.axis_space().clone());

    let constraints = project_nonlinear_constraints(&path, &limits).unwrap();

    assert_eq!(constraints.max_velocity(), None);
    assert_eq!(constraints.max_acceleration(), None);
    assert_eq!(constraints.max_deceleration(), None);
    assert_eq!(constraints.max_jerk(), None);
}

/**
 * Reject finite jerk on moving curved coordinates instead of dropping it.
 */
#[test]
fn finite_jerk_on_a_curved_axis_is_an_explicit_error() {
    let path = quarter_circle();
    let limits = AxisKinematicLimits::builder(path.axis_space().clone())
        .axis("X", AxisKinematicLimit::default().with_jerk(50.0).unwrap())
        .build()
        .unwrap();

    assert!(matches!(
        project_nonlinear_constraints(&path, &limits),
        Err(PlanningError::Profile(
            ProfileError::UnsupportedConstraint { parameter: "jerk" }
        ))
    ));
}
