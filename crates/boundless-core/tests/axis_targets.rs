use boundless_core::{
    AxisConfig, AxisSpace, AxisTarget, AxisTargetError, DistanceMode, resolve_axis_targets,
};

/**
 * Build the axis space shared by these target resolution checks.
 */
fn space() -> AxisSpace {
    AxisSpace::builder()
        .axis(AxisConfig::linear("X"))
        .axis(AxisConfig::linear("Y"))
        .axis(AxisConfig::rotary("A"))
        .build()
        .unwrap()
}

/**
 * Check absolute partial updates while retaining unspecified coordinates.
 */
#[test]
fn resolves_partial_absolute_targets_and_preserves_unspecified_coordinates() {
    let space = space();
    let current = space.position(vec![1.0, 2.0, 3.0]).unwrap();
    let resolved = resolve_axis_targets(
        &current,
        &[AxisTarget::new("A", 90.0), AxisTarget::new("X", -4.5)],
        DistanceMode::Absolute,
    )
    .unwrap();

    assert_eq!(resolved.as_slice(), &[-4.5, 2.0, 90.0]);
}

/**
 * Check incremental offsets are applied to named current coordinates.
 */
#[test]
fn resolves_incremental_offsets_by_name() {
    let space = space();
    let current = space.position(vec![10.0, -2.0, 350.0]).unwrap();
    let resolved = resolve_axis_targets(
        &current,
        &[AxisTarget::new("Y", 5.0), AxisTarget::new("A", 20.0)],
        DistanceMode::Incremental,
    )
    .unwrap();

    assert_eq!(resolved.as_slice(), &[10.0, 3.0, 370.0]);
}

/**
 * Check an empty target list is rejected explicitly.
 */
#[test]
fn rejects_empty_targets() {
    let space = space();
    let current = space.position(vec![1.0, 2.0, 3.0]).unwrap();

    assert_eq!(
        resolve_axis_targets(&current, &[], DistanceMode::Absolute),
        Err(AxisTargetError::EmptyTargets)
    );
}

/**
 * Check invalid names, duplicate axes, and non-finite target values fail.
 */
#[test]
fn reports_unknown_duplicate_and_invalid_targets() {
    let space = space();
    let current = space.position(vec![1.0, 2.0, 3.0]).unwrap();

    assert_eq!(
        resolve_axis_targets(
            &current,
            &[AxisTarget::new("Z", 4.0)],
            DistanceMode::Absolute
        ),
        Err(AxisTargetError::UnknownAxis("Z".to_owned()))
    );
    assert_eq!(
        resolve_axis_targets(
            &current,
            &[AxisTarget::new("X", 4.0), AxisTarget::new("X", 5.0)],
            DistanceMode::Absolute
        ),
        Err(AxisTargetError::DuplicateAxis("X".to_owned()))
    );
    assert_eq!(
        resolve_axis_targets(
            &current,
            &[AxisTarget::new(" X", 4.0)],
            DistanceMode::Absolute
        ),
        Err(AxisTargetError::InvalidAxisName(" X".to_owned()))
    );
    assert_eq!(
        resolve_axis_targets(
            &current,
            &[AxisTarget::new("X", f64::INFINITY)],
            DistanceMode::Absolute
        ),
        Err(AxisTargetError::NonFiniteValue("X".to_owned()))
    );
}

/**
 * Check incremental arithmetic rejects an overflowing resolved coordinate.
 */
#[test]
fn rejects_relative_offset_overflow() {
    let space = space();
    let current = space.position(vec![f64::MAX, 0.0, 0.0]).unwrap();

    assert_eq!(
        resolve_axis_targets(
            &current,
            &[AxisTarget::new("X", f64::MAX)],
            DistanceMode::Incremental
        ),
        Err(AxisTargetError::NonFiniteResolvedCoordinate("X".to_owned()))
    );
}
