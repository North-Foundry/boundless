use boundless_core::{AxisError, AxisSpace};

/**
 * Preserve ordered values, coordinate lookup, and axis-space identity on a
 * valid position.
 */
#[test]
fn constructs_and_inspects_coordinates() {
    let space = AxisSpace::builder()
        .linear("X")
        .rotary("C")
        .build()
        .unwrap();
    let position = space.position([12.5, 90.0]).unwrap();
    assert_eq!(position.as_slice(), &[12.5, 90.0]);
    assert_eq!(position.coordinate("X"), Ok(12.5));
    assert_eq!(position.coordinate("C"), Ok(90.0));
    assert_eq!(position.coordinate_at(1), Ok(90.0));
    assert_eq!(position.axis_space(), &space);
}

/**
 * Return explicit errors for unknown names and invalid coordinate indexes.
 */
#[test]
fn rejects_unknown_names_and_indexes() {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let position = space.position([1.0]).unwrap();
    assert_eq!(
        position.coordinate("Y"),
        Err(AxisError::UnknownAxis("Y".into()))
    );
    assert_eq!(position.coordinate_at(1), Err(AxisError::InvalidAxisId(1)));
}

/**
 * Reject arrays whose number of coordinates differs from the axis-space
 * dimension.
 */
#[test]
fn rejects_dimension_mismatches() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    assert_eq!(
        space.position([1.0]),
        Err(AxisError::DimensionMismatch {
            expected: 2,
            actual: 1
        })
    );
    assert_eq!(
        space.position([1.0, 2.0, 3.0]),
        Err(AxisError::DimensionMismatch {
            expected: 2,
            actual: 3
        })
    );
}

/**
 * Reject NaN and infinite coordinates through mathematical Point validation.
 */
#[test]
fn rejects_non_finite_coordinates() {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    assert_eq!(
        space.position([f64::NAN]),
        Err(AxisError::NonFiniteCoordinate)
    );
    assert_eq!(
        space.position([f64::INFINITY]),
        Err(AxisError::NonFiniteCoordinate)
    );
}

/**
 * Retain structural axis-space information and compare equal-dimensional
 * positions against their actual configured axes.
 */
#[test]
fn positions_retain_axis_space_compatibility() {
    let first = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let equivalent = first.clone();
    let other = AxisSpace::builder()
        .linear("A")
        .linear("B")
        .build()
        .unwrap();
    let first_position = first.position([1.0, 2.0]).unwrap();
    let equivalent_position = equivalent.position([1.0, 2.0]).unwrap();
    let other_position = other.position([1.0, 2.0]).unwrap();
    assert_eq!(
        first_position.axis_space(),
        equivalent_position.axis_space()
    );
    assert_ne!(first_position.axis_space(), other_position.axis_space());
}
