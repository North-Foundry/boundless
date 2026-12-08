use boundless_core::{AxisUnit, MetricError, PathLength};

/**
 * Require a valid length value and unit even for independently measured lengths.
 */
#[test]
fn path_length_validates_scalar_and_unit() {
    for invalid in [-1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(
            PathLength::new(invalid, AxisUnit::Millimeters),
            Err(MetricError::InvalidLength(_))
        ));
    }
    assert!(matches!(
        PathLength::new(1.0, AxisUnit::Custom(String::new())),
        Err(MetricError::Axis(_))
    ));
}
