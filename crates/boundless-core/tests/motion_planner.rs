use std::time::Duration;

use boundless_core::{
    AxisSpace, AxisUnit, FeedRate, MetricError, MotionError, MotionPlanner, MotionTiming,
    PathLength, PathMetric, PlanningError, Position,
};

/**
 * Check the required linear and rotary durations and equivalent feed units.
 */
#[test]
fn plans_linear_and_angular_feeds() {
    let linear = AxisSpace::builder().linear("X").build().unwrap();
    let rotary = AxisSpace::builder().rotary("A").build().unwrap();
    let planner = MotionPlanner::default();
    for (axes, length, feed, expected) in [
        (
            &linear,
            10.0,
            FeedRate::millimeters_per_minute(600.0).unwrap(),
            1,
        ),
        (
            &linear,
            10.0,
            FeedRate::millimeters_per_second(10.0).unwrap(),
            1,
        ),
        (
            &linear,
            50.0,
            FeedRate::millimeters_per_minute(300.0).unwrap(),
            10,
        ),
        (
            &rotary,
            90.0,
            FeedRate::degrees_per_minute(180.0).unwrap(),
            30,
        ),
        (
            &rotary,
            90.0,
            FeedRate::degrees_per_second(3.0).unwrap(),
            30,
        ),
    ] {
        let movement = planner
            .plan_linear(
                axes.position([0.0]).unwrap(),
                axes.position([length]).unwrap(),
                feed,
            )
            .unwrap();
        assert_eq!(movement.duration(), Duration::from_secs(expected));
        assert_eq!(movement.path_length().unwrap().value(), length);
        assert_eq!(movement.timing(), MotionTiming::FeedRate(feed));
    }
}

/**
 * Use the diagonal length to set time and preserve exact interpolation endpoints.
 */
#[test]
fn diagonal_feed_rounds_up_and_samples_from_original_endpoints() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let start = axes.position([-2.0, 3.0]).unwrap();
    let target = axes.position([8.0, 13.0]).unwrap();
    let movement = MotionPlanner::new()
        .plan_linear(
            start.clone(),
            target.clone(),
            FeedRate::millimeters_per_minute(600.0).unwrap(),
        )
        .unwrap();
    assert_eq!(movement.duration(), Duration::from_nanos(1_414_213_563));
    assert!((movement.path_length().unwrap().value() - 10.0 * 2.0_f64.sqrt()).abs() < 1e-14);
    assert_eq!(movement.position_at(Duration::ZERO).unwrap(), start);
    assert_eq!(movement.position_at(movement.duration()).unwrap(), target);
    let first_second = movement.position_at(Duration::from_secs(1)).unwrap();
    assert!((first_second.coordinate("X").unwrap() - 5.071_067_808_730_95).abs() < 1e-12);
}

/**
 * Retain explicit time for stationary and metricless movements.
 */
#[test]
fn duration_planning_does_not_depend_on_path_length() {
    let mixed = AxisSpace::builder()
        .linear("X")
        .rotary("A")
        .generic("W", "counts")
        .build()
        .unwrap();
    let start = mixed.position([0.0; 3]).unwrap();
    let target = mixed.position([1.0, 2.0, 3.0]).unwrap();
    let duration = Duration::from_millis(7);
    for target in [start.clone(), target] {
        let movement = MotionPlanner::new()
            .plan_linear(start.clone(), target.clone(), duration)
            .unwrap();
        assert_eq!(movement.duration(), duration);
        assert_eq!(movement.timing(), MotionTiming::Duration(duration));
        assert!(movement.path_length().is_none());
        assert_eq!(movement.position_at(duration).unwrap(), target);
    }
}

/**
 * Distinguish invalid geometry, incompatible units and space, zero length,
 * unsupported metrics, and invalid explicit time.
 */
#[test]
fn reports_specific_planning_errors() {
    let planner = MotionPlanner::new();
    let x = AxisSpace::builder().linear("X").build().unwrap();
    let y = AxisSpace::builder().linear("Y").build().unwrap();
    let mixed = AxisSpace::builder()
        .linear("X")
        .rotary("A")
        .build()
        .unwrap();
    let start = x.position([0.0]).unwrap();
    let target = x.position([1.0]).unwrap();
    let feed = FeedRate::millimeters_per_second(1.0).unwrap();
    assert!(matches!(
        planner.plan_linear(start.clone(), start.clone(), feed),
        Err(PlanningError::ZeroLength)
    ));
    assert!(matches!(
        planner.plan_linear(
            start.clone(),
            target.clone(),
            FeedRate::degrees_per_second(1.0).unwrap()
        ),
        Err(PlanningError::IncompatibleFeedUnit { .. })
    ));
    assert!(matches!(
        planner.plan_linear(start.clone(), target, Duration::ZERO),
        Err(PlanningError::Geometry(MotionError::ZeroDuration))
    ));
    assert!(matches!(
        planner.plan_linear(start, y.position([1.0]).unwrap(), feed),
        Err(PlanningError::Geometry(MotionError::IncompatibleAxisSpace))
    ));
    assert!(matches!(
        planner.plan_linear(
            mixed.position([0.0, 0.0]).unwrap(),
            mixed.position([1.0, 0.0]).unwrap(),
            feed
        ),
        Err(PlanningError::Metric(MetricError::UnsupportedAxisSpace))
    ));
}

/**
 * Round fractional positive durations upward while keeping a large supported
 * duration intact and rejecting both finite and overflowing out-of-range ratios.
 */
#[test]
fn handles_duration_quantization_and_numerical_limits() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let start = axes.position([0.0]).unwrap();
    let planner = MotionPlanner::new();
    for (target, feed, expected) in [
        (1.0, 3.0e8, Duration::from_nanos(4)),
        (1.0, 1.0e9, Duration::from_nanos(1)),
        (1.0, f64::MAX, Duration::from_nanos(1)),
        (f64::from_bits(1), f64::MAX, Duration::from_nanos(1)),
        (2.0_f64.powi(63), 1.0, Duration::from_secs(1 << 63)),
    ] {
        let movement = planner
            .plan_linear(
                start.clone(),
                axes.position([target]).unwrap(),
                FeedRate::millimeters_per_second(feed).unwrap(),
            )
            .unwrap();
        assert_eq!(movement.duration(), expected);
    }
    for (target, feed) in [(2.0_f64.powi(64), 1.0), (1.0, f64::from_bits(1))] {
        assert!(matches!(
            planner.plan_linear(
                start.clone(),
                axes.position([target]).unwrap(),
                FeedRate::millimeters_per_second(feed).unwrap()
            ),
            Err(PlanningError::UnrepresentableDuration)
        ));
    }
}

struct ApplicationMetric;

impl PathMetric for ApplicationMetric {
    /**
     * Supply a known commissioned segment length for this test.
     */
    fn linear_length(&self, _: &Position, _: &Position) -> Result<PathLength, MetricError> {
        PathLength::new(4.0, AxisUnit::Millimeters)
    }
}

/**
 * Use the selected metric to resolve both the retained length and execution.
 */
#[test]
fn uses_an_explicitly_configured_metric() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let movement = MotionPlanner::with_metric(ApplicationMetric)
        .plan_linear(
            axes.position([0.0]).unwrap(),
            axes.position([2.0]).unwrap(),
            FeedRate::millimeters_per_second(2.0).unwrap(),
        )
        .unwrap();
    assert_eq!(movement.path_length().unwrap().value(), 4.0);
    assert_eq!(movement.duration(), Duration::from_secs(2));
}

/**
 * Quantize the exact ratio of the binary64 inputs and the feed's time basis.
 */
#[test]
fn quantizes_before_losing_the_division_remainder() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let start = axes.position([0.0]).unwrap();
    let planner = MotionPlanner::new();
    let subnormal = f64::from_bits(31);
    for (length, feed, expected) in [
        (
            303.0,
            FeedRate::millimeters_per_second(300.0).unwrap(),
            Duration::from_millis(1010),
        ),
        (
            subnormal,
            FeedRate::millimeters_per_minute(subnormal).unwrap(),
            Duration::from_secs(60),
        ),
        (
            2.0_f64.powi(63),
            FeedRate::millimeters_per_second(3.0).unwrap(),
            Duration::new(3_074_457_345_618_258_602, 666_666_667),
        ),
    ] {
        let movement = planner
            .plan_linear(start.clone(), axes.position([length]).unwrap(), feed)
            .unwrap();
        assert_eq!(movement.duration(), expected);
    }
}

/**
 * Reject a stationary feed move even when an application metric returns a
 * nonzero value.
 */
#[test]
fn stationary_feed_cannot_be_enabled_by_a_metric() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let position = axes.position([5.0]).unwrap();
    let result = MotionPlanner::with_metric(ApplicationMetric).plan_linear(
        position.clone(),
        position,
        FeedRate::millimeters_per_second(1.0).unwrap(),
    );
    assert!(matches!(result, Err(PlanningError::ZeroLength)));
}
