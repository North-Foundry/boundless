use boundless_math::{Point, Scalar, Tolerance, Vector};

/**
 * Check affine translations, displacement direction, and interpolation.
 */
#[test]
fn point_arithmetic() {
    let start = Point::new([-0.5, 2.25]).unwrap();
    let target = Point::new([2.5, -1.75]).unwrap();
    let displacement = Vector::new([3.0, -4.0]).unwrap();
    assert_eq!(start.dimension(), 2);
    assert_eq!(start.coordinate(1), Some(2.25));
    assert_eq!(start.displacement_to(&target).unwrap(), displacement);
    assert_eq!(start.translated(&displacement).unwrap(), target);
    assert_eq!(target.translated_back(&displacement).unwrap(), start);
    assert_eq!(start.distance_to(&target).unwrap(), 5.0);
    assert_eq!(
        start.interpolate(&target, 0.25).unwrap().as_slice(),
        [0.25, 1.25]
    );
    assert_eq!(Point::origin(3).unwrap().as_slice(), [0.0; 3]);
}

/**
 * Verify relative and absolute tolerances and distinguish them from equality.
 */
#[test]
fn explicit_tolerances() {
    let tolerance = Tolerance::new(1e-10, 1e-8).unwrap();
    let first = Point::new([0.0, 1e6]).unwrap();
    let second = Point::new([1e-11, 1e6 + 0.005]).unwrap();
    assert_ne!(first, second);
    assert!(first.approximately_equals(&second, tolerance));
    assert!(!first.approximately_equals(&Point::new([0.0]).unwrap(), tolerance));
    assert!(!tolerance.matches(Scalar::INFINITY, Scalar::INFINITY));
}
