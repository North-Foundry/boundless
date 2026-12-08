use boundless_core::{
    AxisLimit, AxisLimitBoundary, AxisLimits, AxisLimitsError, AxisSpace, AxisUnit,
};

/**
 * Build a one-dimensional millimeter coordinate space for limit tests.
 */
fn linear_space() -> AxisSpace {
    AxisSpace::builder().linear("X").build().unwrap()
}

/**
 * Check finite inclusive bounds, units, and invalid typed limit definitions.
 */
#[test]
fn limits_reject_coordinates_outside_inclusive_bounds() {
    let space = linear_space();
    let limits = AxisLimits::new(
        space.clone(),
        vec![AxisLimit::new(Some(-2.0), Some(5.0)).unwrap()],
    )
    .unwrap();

    assert!(
        limits
            .check_position(&space.position([-2.0]).unwrap())
            .is_ok()
    );
    assert!(
        limits
            .check_position(&space.position([5.0]).unwrap())
            .is_ok()
    );
    let error = limits
        .check_position(&space.position([5.5]).unwrap())
        .unwrap_err();
    let violation = match error {
        boundless_core::AxisLimitsCheckError::Violation(violation) => violation,
        error => panic!("expected a bound violation, received {error}"),
    };
    assert_eq!(violation.axis_name, "X");
    assert_eq!(violation.value, 5.5);
    assert_eq!(violation.bound, 5.0);
    assert_eq!(violation.boundary, AxisLimitBoundary::Maximum);
    assert_eq!(violation.unit, AxisUnit::Millimeters);
}

/**
 * Reject malformed limits before they can be used by a validator.
 */
#[test]
fn limit_configuration_requires_finite_ordered_bounds_and_matching_dimensions() {
    assert!(matches!(
        AxisLimit::new(Some(2.0), Some(1.0)),
        Err(AxisLimitsError::InvertedBounds { .. })
    ));
    assert_eq!(
        AxisLimit::new(Some(f64::INFINITY), None),
        Err(AxisLimitsError::NonFiniteBound)
    );
    assert!(matches!(
        AxisLimits::new(linear_space(), vec![]),
        Err(AxisLimitsError::DimensionMismatch { .. })
    ));
}

/**
 * Resolve named bounds and reject unknown or repeated axis names.
 */
#[test]
fn named_limit_builder_detects_unknown_and_duplicate_axes() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let limits = AxisLimits::builder(space.clone())
        .axis("Y", AxisLimit::new(None, Some(4.0)).unwrap())
        .build()
        .unwrap();
    assert!(
        limits
            .check_position(&space.position([0.0, 4.0]).unwrap())
            .is_ok()
    );
    assert!(
        limits
            .check_position(&space.position([0.0, 4.1]).unwrap())
            .is_err()
    );
    assert_eq!(
        AxisLimits::builder(space.clone())
            .axis("Z", AxisLimit::default())
            .build(),
        Err(AxisLimitsError::UnknownAxis("Z".to_owned()))
    );
    assert_eq!(
        AxisLimits::builder(space)
            .axis("X", AxisLimit::default())
            .axis("X", AxisLimit::default())
            .build(),
        Err(AxisLimitsError::DuplicateAxisName("X".to_owned()))
    );
}
