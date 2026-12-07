use boundless_core::{AxisSpace, LinearPath, MotionError, Path};
use boundless_math::Scalar;

/**
 * Check synchronized interpolation at both endpoints and the midpoint.
 */
#[test]
fn synchronized_three_dimensional_linear_path() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let path = LinearPath::new(
        space.position([0.0; 3]).unwrap(),
        space.position([10.0, 20.0, 30.0]).unwrap(),
    )
    .unwrap();
    let mut output = [0.0; 3];
    for (progress, expected) in [
        (0.0, [0.0; 3]),
        (0.25, [2.5, 5.0, 7.5]),
        (0.5, [5.0, 10.0, 15.0]),
        (1.0, [10.0, 20.0, 30.0]),
    ] {
        path.sample(progress, &mut output).unwrap();
        assert_eq!(output, expected);
    }
    assert!(matches!(
        path.sample(Scalar::NAN, &mut output),
        Err(MotionError::InvalidProgress(_))
    ));
    assert!(matches!(
        path.sample(0.5, &mut []),
        Err(MotionError::OutputDimension { .. })
    ));
}

/**
 * Check negative and stationary coordinates, continuous rotary interpolation
 * and a constant path in a four-dimensional space.
 */
#[test]
fn mixed_axes_and_zero_displacements() {
    let space = AxisSpace::builder()
        .linear("slide")
        .linear("lift")
        .rotary("swivel")
        .linear("depth")
        .build()
        .unwrap();
    let start = space.position([-4.5, 2.0, 350.0, 9.0]).unwrap();
    let target = space.position([1.5, 2.0, 10.0, -3.0]).unwrap();
    let mut output = [0.0; 4];
    LinearPath::new(start.clone(), target)
        .unwrap()
        .sample(0.5, &mut output)
        .unwrap();
    assert_eq!(output, [-1.5, 2.0, 180.0, 3.0]);
    LinearPath::new(start.clone(), start.clone())
        .unwrap()
        .sample(0.75, &mut output)
        .unwrap();
    assert_eq!(output, start.as_slice());
}

/**
 * Reject endpoint definitions with the same dimensionality but different axes.
 */
#[test]
fn incompatible_endpoints() {
    let first = AxisSpace::builder().linear("X").build().unwrap();
    let second = AxisSpace::builder().linear("Y").build().unwrap();
    assert!(matches!(
        LinearPath::new(
            first.position([0.0]).unwrap(),
            second.position([0.0]).unwrap()
        ),
        Err(MotionError::IncompatibleAxisSpace)
    ));
}
