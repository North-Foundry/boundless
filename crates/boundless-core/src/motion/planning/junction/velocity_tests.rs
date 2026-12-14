use super::{continuous, velocities_match};
use crate::{AxisSpace, Geometry, LinearPath};
use boundless_math::Scalar;

/**
 * Build an ordered linear axis space for the requested runtime dimension.
 */
fn axes(dimension: usize) -> AxisSpace {
    let mut builder = AxisSpace::builder();
    for index in 0..dimension {
        builder = builder.linear(format!("axis-{index}"));
    }
    builder.build().unwrap()
}

/**
 * Build a runtime-dimensional linear geometry from its ordered endpoint arrays.
 */
fn line(start: &[Scalar], target: &[Scalar]) -> Geometry {
    assert_eq!(start.len(), target.len());
    let axes = axes(start.len());
    LinearPath::new(
        axes.position(start.to_vec()).unwrap(),
        axes.position(target.to_vec()).unwrap(),
    )
    .unwrap()
    .into()
}

/**
 * Construct a line whose stored endpoint difference is replaced by a
 * validated local displacement, as used for trimmed affine arms.
 */
fn local_line(start: &[Scalar], target: &[Scalar], displacement: &[Scalar]) -> Geometry {
    assert_eq!(start.len(), target.len());
    assert_eq!(start.len(), displacement.len());
    let axes = axes(start.len());
    LinearPath::with_local_displacement(
        axes.position(start.to_vec()).unwrap(),
        axes.position(target.to_vec()).unwrap(),
        displacement.to_vec(),
    )
    .unwrap()
    .into()
}

/**
 * Check the realized products independently of tangent classification.
 * A moving component rounding to zero must fail even when both sides agree.
 */
#[test]
fn velocity_comparison_preserves_numerical_edges() {
    let tiny = Scalar::from_bits(1);
    let epsilon = Scalar::EPSILON;
    for (delta, exit, entry, expected) in [
        (1.0, 1.0, 1.0, true),
        (1.0, 1.0, 1.0 + 64.0 * epsilon, true),
        (1.0, 1.0, 1.0 + 65.0 * epsilon, false),
        (tiny, 1.0, 1.0, true),
        (tiny, 1.0, 2.0, false),
        (tiny, 0.25, 0.25, false),
        (Scalar::MAX / 2.0, 4.0, 4.0, false),
    ] {
        let left = line(&[0.0], &[delta]);
        let right = line(&[delta], &[delta * 2.0]);
        assert_eq!(
            velocities_match(&left, exit, &right, entry),
            expected,
            "delta {delta}, exit {exit}, entry {entry}"
        );
    }
    let left = line(&[0.0, 0.0], &[2.0, 0.0]);
    for target in [[4.0, 1.0], [0.0, 0.0]] {
        assert!(!velocities_match(
            &left,
            1.0,
            &line(&[2.0, 0.0], &target),
            1.0
        ));
    }
}

/**
 * Use the retained displacement even when rounded endpoints imply a different slope.
 */
#[test]
fn velocity_comparison_uses_retained_local_displacements() {
    let origin = 1.0e16;
    let left = local_line(&[origin], &[origin + 2.0], &[1.0]);
    let right = local_line(&[origin + 2.0], &[origin + 4.0], &[1.0]);
    assert!(continuous(&left, 1.0, &right, 1.0));
    assert!(velocities_match(&left, 3.0, &right, 3.0));

    let differing = line(&[origin + 2.0], &[origin + 4.0]);
    assert!(!continuous(&left, 1.0, &differing, 1.0));
    assert!(!velocities_match(&left, 3.0, &differing, 3.0));
}

/**
 * Compare ordinary high-dimensional lines and verify a late-axis mismatch is
 * rejected at both 32 and 64 dimensions without skipping trailing components.
 */
#[test]
fn velocity_comparison_checks_late_axes_in_large_spaces() {
    for dimension in [32, 64] {
        let start = vec![0.0; dimension];
        let target = vec![1.0; dimension];
        let left = line(&start, &target);
        let mut end = vec![2.0; dimension];
        let right = line(&target, &end);
        let length = (dimension as Scalar).sqrt();
        assert!(continuous(&left, length, &right, length));
        assert!(velocities_match(&left, 2.0, &right, 2.0));

        end[dimension - 1] = 3.0;
        let mismatched = line(&target, &end);
        assert!(!continuous(&left, length, &mismatched, length));
        assert!(!velocities_match(&left, 2.0, &mismatched, 2.0));
    }
}
