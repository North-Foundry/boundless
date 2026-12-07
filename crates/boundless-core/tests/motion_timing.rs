use std::time::Duration;

use boundless_core::{AxisUnit, FeedRate, FeedRateError, FeedUnit, MotionTiming};

/**
 * Check every feed constructor, its original request, and the per-second basis.
 */
#[test]
fn feed_units_preserve_the_request_and_convert_to_seconds() {
    for (feed, value, unit, expected, axis_unit, symbol) in [
        (
            FeedRate::millimeters_per_minute(600.0),
            600.0,
            FeedUnit::MillimetersPerMinute,
            10.0,
            AxisUnit::Millimeters,
            "mm/min",
        ),
        (
            FeedRate::millimeters_per_second(10.0),
            10.0,
            FeedUnit::MillimetersPerSecond,
            10.0,
            AxisUnit::Millimeters,
            "mm/s",
        ),
        (
            FeedRate::degrees_per_minute(360.0),
            360.0,
            FeedUnit::DegreesPerMinute,
            6.0,
            AxisUnit::Degrees,
            "deg/min",
        ),
        (
            FeedRate::degrees_per_second(6.0),
            6.0,
            FeedUnit::DegreesPerSecond,
            6.0,
            AxisUnit::Degrees,
            "deg/s",
        ),
    ] {
        let feed = feed.unwrap();
        assert_eq!(feed.value(), value);
        assert_eq!(feed.unit(), unit);
        assert_eq!(feed.per_second(), expected);
        assert_eq!(unit.coordinate_unit(), axis_unit);
        assert_eq!(unit.to_string(), symbol);
        assert_eq!(MotionTiming::from(feed), MotionTiming::FeedRate(feed));
    }
    let duration = Duration::from_secs(2);
    assert_eq!(
        MotionTiming::from(duration),
        MotionTiming::Duration(duration)
    );
}

/**
 * Reject all nonpositive and nonfinite inputs, plus conversion to zero.
 */
#[test]
fn invalid_values_fail_before_a_feed_can_be_constructed() {
    for value in [0.0, -0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(
            FeedRate::millimeters_per_second(value),
            Err(FeedRateError::InvalidValue(_))
        ));
    }
    let smallest = f64::from_bits(1);
    assert_eq!(
        FeedRate::millimeters_per_minute(smallest),
        Err(FeedRateError::UnrepresentableConversion)
    );
    assert_eq!(
        FeedRate::degrees_per_second(smallest).unwrap().per_second(),
        smallest
    );
}

/**
 * Convert only within a coordinate family and reject conversion overflow.
 */
#[test]
fn explicit_conversions_preserve_the_family_and_check_range() {
    let feed = FeedRate::degrees_per_second(3.0).unwrap();
    let per_minute = feed.converted_to(FeedUnit::DegreesPerMinute).unwrap();
    assert_eq!(per_minute.value(), 180.0);
    assert_eq!(
        per_minute.converted_to(FeedUnit::DegreesPerSecond),
        Ok(feed)
    );
    assert!(matches!(
        feed.converted_to(FeedUnit::MillimetersPerSecond),
        Err(FeedRateError::IncompatibleUnits { .. })
    ));
    assert_eq!(
        FeedRate::millimeters_per_second(f64::MAX)
            .unwrap()
            .converted_to(FeedUnit::MillimetersPerMinute),
        Err(FeedRateError::UnrepresentableConversion)
    );
}
