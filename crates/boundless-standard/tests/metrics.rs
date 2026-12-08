use boundless_core::{AxisConfig, AxisKind, AxisSpace, AxisUnit, MetricError, PathMetric};
use boundless_standard::metrics::EuclideanMetric;

/**
 * Measure signed displacements in one through four dimensions, including
 * nonzero origins and stationary axes.
 */
#[test]
fn measures_homogeneous_linear_spaces_in_millimeters() {
    let metric = EuclideanMetric;
    for (start, target, expected) in [
        (vec![5.0], vec![-3.0], 8.0),
        (vec![0.0, 0.0], vec![3.0, 4.0], 5.0),
        (vec![5.0, -2.0, 10.0], vec![8.0, 2.0, 10.0], 5.0),
        (vec![0.0; 4], vec![-1.0, 1.0, -1.0, 1.0], 2.0),
        (vec![1.0, -2.0], vec![1.0, -2.0], 0.0),
    ] {
        let axes = (0..start.len())
            .fold(AxisSpace::builder(), |axes, index| {
                axes.linear(format!("X{index}"))
            })
            .build()
            .unwrap();
        let length = metric
            .linear_length(
                &axes.position(start).unwrap(),
                &axes.position(target).unwrap(),
            )
            .unwrap();
        assert_eq!(length.value(), expected);
        assert_eq!(length.unit(), &AxisUnit::Millimeters);
    }
}

/**
 * Interpret rotary displacements as continuous degree coordinate distances.
 */
#[test]
fn measures_homogeneous_rotary_spaces_in_degrees() {
    let axes = AxisSpace::builder()
        .rotary("A")
        .rotary("B")
        .build()
        .unwrap();
    let length = EuclideanMetric
        .linear_length(
            &axes.position([0.0, 0.0]).unwrap(),
            &axes.position([30.0, -40.0]).unwrap(),
        )
        .unwrap();
    assert_eq!(length.value(), 50.0);
    assert_eq!(length.unit(), &AxisUnit::Degrees);
}

/**
 * Reject unsupported configured axes even when their coordinates stay fixed.
 */
#[test]
fn rejects_metricless_and_incompatible_spaces() {
    let target = [12.0, 0.0];
    for axes in [
        AxisSpace::builder()
            .linear("X")
            .rotary("A")
            .build()
            .unwrap(),
        AxisSpace::builder()
            .linear("X")
            .axis(AxisConfig::new(
                "U",
                AxisKind::Generic,
                AxisUnit::Millimeters,
            ))
            .build()
            .unwrap(),
        AxisSpace::builder()
            .linear("X")
            .axis(AxisConfig::new(
                "U",
                AxisKind::Linear,
                AxisUnit::Custom("in".into()),
            ))
            .build()
            .unwrap(),
    ] {
        assert_eq!(
            EuclideanMetric.linear_length(
                &axes.position([0.0; 2]).unwrap(),
                &axes.position(target).unwrap()
            ),
            Err(MetricError::UnsupportedAxisSpace)
        );
    }
    let start = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
        .position([0.0; 2])
        .unwrap();
    let target = AxisSpace::builder()
        .linear("Y")
        .linear("X")
        .build()
        .unwrap()
        .position(target)
        .unwrap();
    assert_eq!(
        EuclideanMetric.linear_length(&start, &target),
        Err(MetricError::IncompatibleAxisSpace)
    );
}

/**
 * Reuse the scaled norm for large and subnormal components and reject overflow.
 */
#[test]
fn measures_extreme_values_without_naive_squared_norm_overflow() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let origin = axes.position([0.0; 2]).unwrap();
    let large = EuclideanMetric
        .linear_length(&origin, &axes.position([3e200, 4e200]).unwrap())
        .unwrap();
    assert!((large.value() / 5e200 - 1.0).abs() < 1e-15);
    let tiny = EuclideanMetric
        .linear_length(&origin, &axes.position([f64::from_bits(1), 0.0]).unwrap())
        .unwrap();
    assert_eq!(tiny.value(), f64::from_bits(1));
    let maximum = axes.position([f64::MAX; 2]).unwrap();
    assert!(matches!(
        EuclideanMetric.linear_length(&origin, &maximum),
        Err(MetricError::Math(_))
    ));
    assert!(matches!(
        EuclideanMetric.linear_length(&axes.position([-f64::MAX, 0.0]).unwrap(), &maximum),
        Err(MetricError::Math(_))
    ));
}

/**
 * Verify the extracted public metric preserves core's shared measurement.
 */
#[test]
fn euclidean_metric_matches_core_shared_measurement() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let start = axes.position([1.0, -2.0]).unwrap();
    let target = axes.position([4.0, 2.0]).unwrap();
    assert_eq!(
        EuclideanMetric.linear_length(&start, &target),
        boundless_core::euclidean_linear_length(&start, &target)
    );
}
