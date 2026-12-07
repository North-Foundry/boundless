use boundless_math::{Tolerance, Vector};

/**
 * Check displacement arithmetic and norms with fractional coordinates.
 */
#[test]
fn vector_arithmetic() {
    let first = Vector::new([1.5, -2.0]).unwrap();
    let second = Vector::new([0.75, 4.0]).unwrap();
    assert_eq!(first.dimension(), 2);
    assert_eq!(first.component(1), Some(-2.0));
    assert_eq!(first.component(2), None);
    assert_eq!(first.add(&second).unwrap().as_slice(), [2.25, 2.0]);
    assert_eq!(first.subtract(&second).unwrap().as_slice(), [0.75, -6.0]);
    assert_eq!(first.scale(-2.0).unwrap().as_slice(), [-3.0, 4.0]);
    assert_eq!(first.divide(2.0).unwrap().as_slice(), [0.75, -1.0]);
    assert_eq!(first.dot(&second).unwrap(), -6.875);
    assert_eq!(first.squared_norm().unwrap(), 6.25);
    assert_eq!(first.norm().unwrap(), 2.5);
    let expected = Vector::new([0.6, -0.8]).unwrap();
    assert!(
        first
            .normalized()
            .unwrap()
            .approximately_equals(&expected, Tolerance::new(1e-14, 1e-14).unwrap())
    );
}
