use boundless_math::{MathError, Point, Scalar, Tolerance, Vector};

/**
 * Verify invalid dimensions, parameters, results and tolerance bounds.
 */
#[test]
fn rejects_invalid_inputs_and_results() {
    let large = Vector::new([Scalar::MAX]).unwrap();
    let zero = Vector::zero(1).unwrap();
    let mismatched = Vector::zero(2).unwrap();
    assert_eq!(Vector::zero(0), Err(MathError::InvalidDimension));
    assert_eq!(Point::origin(0), Err(MathError::InvalidDimension));
    assert_eq!(Point::new([Scalar::NAN]), Err(MathError::NonFiniteInput));
    assert_eq!(
        Vector::new([Scalar::INFINITY]),
        Err(MathError::NonFiniteInput)
    );
    assert_eq!(large.divide(-0.0), Err(MathError::DivisionByZero));
    assert_eq!(zero.normalized(), Err(MathError::ZeroNorm));
    assert_eq!(large.add(&large), Err(MathError::NonFiniteResult));
    assert_eq!(large.scale(2.0), Err(MathError::NonFiniteResult));
    assert_eq!(large.squared_norm(), Err(MathError::NonFiniteResult));
    assert_eq!(
        large.dot(&mismatched),
        Err(MathError::DimensionMismatch {
            expected: 1,
            actual: 2
        })
    );
    assert_eq!(
        Point::origin(1).unwrap().translated(&mismatched),
        Err(MathError::DimensionMismatch {
            expected: 1,
            actual: 2
        })
    );
    assert_eq!(Tolerance::new(-1.0, 0.0), Err(MathError::InvalidTolerance));
    assert_eq!(
        Tolerance::new(0.0, Scalar::NAN),
        Err(MathError::InvalidTolerance)
    );
}

/**
 * Check that stable norms, normalization, distance and interpolation handle
 * magnitudes that would overflow or underflow a naive intermediate.
 */
#[test]
fn extreme_finite_values() {
    let tiny = Vector::new([Scalar::from_bits(1), 0.0]).unwrap();
    assert_eq!(tiny.normalized().unwrap().as_slice(), [1.0, 0.0]);
    let tiny_components = Vector::new([Scalar::from_bits(1); 4]).unwrap();
    assert_eq!(tiny_components.norm().unwrap(), Scalar::from_bits(2));
    let tiny_squares = Vector::new([1e-162; 4]).unwrap();
    assert_eq!(tiny_squares.squared_norm().unwrap(), Scalar::from_bits(1));
    let huge = Vector::new([Scalar::MAX, Scalar::MAX]).unwrap();
    assert_eq!(huge.norm(), Err(MathError::NonFiniteResult));
    assert_eq!(
        huge.normalized().unwrap().as_slice(),
        [1.0 / 2.0_f64.sqrt(); 2]
    );
    let opposite = Point::new([-Scalar::MAX]).unwrap();
    let positive = Point::new([Scalar::MAX]).unwrap();
    assert_eq!(
        Point::origin(1).unwrap().distance_to(&positive).unwrap(),
        Scalar::MAX
    );
    assert_eq!(
        opposite.interpolate(&positive, 0.5).unwrap().as_slice(),
        [0.0]
    );
    assert_eq!(
        opposite.interpolate(&positive, Scalar::NAN),
        Err(MathError::InvalidProgress)
    );
    assert!(
        !Tolerance::new(Scalar::MAX, 1.5)
            .unwrap()
            .matches(-Scalar::MAX, Scalar::MAX)
    );
    assert!(
        Tolerance::new(0.0, 2.0)
            .unwrap()
            .matches(-Scalar::MAX, Scalar::MAX)
    );
}

/**
 * Preserve small midpoint residuals between large opposite-sign coordinates.
 */
#[test]
fn preserves_a_cancelling_midpoint() {
    let start = Point::new([1e16]).unwrap();
    let target = Point::new([-9_999_999_999_999_998.0]).unwrap();
    assert_eq!(start.interpolate(&target, 0.5).unwrap().as_slice(), [1.0]);
    assert_eq!(target.interpolate(&start, 0.5).unwrap().as_slice(), [1.0]);
}

/**
 * Reject impossible allocation capacities without panicking.
 */
#[test]
fn rejects_unrepresentable_dimensions() {
    let dimension = usize::MAX;
    let expected = MathError::AllocationFailed { dimension };
    assert_eq!(Vector::zero(dimension), Err(expected.clone()));
    assert_eq!(Point::origin(dimension), Err(expected));
}
