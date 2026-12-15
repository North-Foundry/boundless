use super::*;

fn definition(
    id: &str,
    unit: MetricUnit,
    direction: MetricDirection,
    tolerance: MetricTolerance,
) -> MetricDefinition {
    MetricDefinition::new(
        id,
        id,
        unit,
        direction,
        tolerance,
        MetricComparability::new(
            "sample.benchmark",
            1,
            1,
            1,
            MetricMode::Latency,
            MetricAggregation::Median,
        ),
    )
    .expect("definition")
}

fn deterministic_definition(
    id: &str,
    unit: MetricUnit,
    direction: MetricDirection,
) -> MetricDefinition {
    let mut definition = definition(id, unit, direction, MetricTolerance::exact());
    definition.comparability.reliability = MetricReliability::Deterministic;
    definition
}

#[test]
fn summarizes_and_gates_percentiles_from_the_available_samples() {
    let samples: Vec<f64> = (1..=100).map(f64::from).collect();
    let summary =
        MetricSummary::from_samples(&samples, MetricAggregation::Median).expect("summary");
    assert_eq!(summary.value, 50.0);
    assert_eq!(summary.p90, Some(90.0));
    assert_eq!(summary.p95, Some(95.0));
    assert_eq!(summary.p99, Some(99.0));
    assert_eq!(summary.p999, None);
    let small =
        MetricSummary::from_samples(&[1.0, 2.0, 3.0], MetricAggregation::Mean).expect("small");
    assert_eq!(small.value, 2.0);
    assert_eq!(small.p90, None);
}

#[test]
fn converts_time_units_and_rejects_cross_family_conversion() {
    let value = MetricUnit::convert(1_500.0, MetricUnit::Nanoseconds, MetricUnit::Microseconds)
        .expect("conversion");
    assert!((value - 1.5).abs() < 1e-12);
    let seconds =
        MetricUnit::convert(250.0, MetricUnit::Milliseconds, MetricUnit::Seconds).expect("seconds");
    assert!((seconds - 0.25).abs() < 1e-12);
    assert_eq!(
        MetricUnit::convert(1.0, MetricUnit::Bytes, MetricUnit::Seconds),
        None
    );
}

#[test]
fn classifies_directions_tolerances_and_zero_baselines() {
    let exact =
        deterministic_definition("allocs", MetricUnit::Count, MetricDirection::LowerIsBetter);
    let baseline = MetricValue::from_value(exact.clone(), 0.0).expect("baseline");
    let candidate = MetricValue::from_value(exact.clone(), 1.0).expect("candidate");
    let comparison = compare_metric_values(Some(&baseline), Some(&candidate));
    assert_eq!(comparison.status, MetricStatus::Regressed);
    assert_eq!(comparison.percent_difference, None);

    let throughput = deterministic_definition(
        "throughput",
        MetricUnit::OperationsPerSecond,
        MetricDirection::HigherIsBetter,
    );
    let baseline = MetricValue::from_value(throughput.clone(), 100.0).expect("baseline");
    let candidate = MetricValue::from_value(throughput, 120.0).expect("candidate");
    assert_eq!(
        compare_metric_values(Some(&baseline), Some(&candidate)).status,
        MetricStatus::Improved
    );

    let neutral =
        deterministic_definition("operations", MetricUnit::Count, MetricDirection::Neutral);
    let baseline = MetricValue::from_value(neutral.clone(), 10.0).expect("baseline");
    let candidate = MetricValue::from_value(neutral, 12.0).expect("candidate");
    assert_eq!(
        compare_metric_values(Some(&baseline), Some(&candidate)).status,
        MetricStatus::Informational
    );
}

#[test]
fn marks_incompatible_definitions_without_inventing_deltas() {
    let latency = definition(
        "latency",
        MetricUnit::Nanoseconds,
        MetricDirection::LowerIsBetter,
        MetricTolerance::noisy(0.10),
    );
    let mut other = latency.clone();
    other.comparability.methodology_version += 1;
    let baseline = MetricValue::from_value(latency, 100.0).expect("baseline");
    let candidate = MetricValue::from_value(other, 80.0).expect("candidate");
    let comparison = compare_metric_values(Some(&baseline), Some(&candidate));
    assert_eq!(comparison.status, MetricStatus::NotComparable);
    assert_eq!(comparison.absolute_difference, None);
    assert_eq!(comparison.percent_difference, None);
}

#[test]
fn statistical_variation_can_make_a_difference_inconclusive() {
    let latency = definition(
        "latency",
        MetricUnit::Nanoseconds,
        MetricDirection::LowerIsBetter,
        MetricTolerance::noisy(0.05),
    );
    let baseline =
        MetricValue::from_samples(latency.clone(), &[100.0, 90.0, 110.0, 95.0]).expect("baseline");
    let candidate =
        MetricValue::from_samples(latency, &[120.0, 80.0, 130.0, 90.0]).expect("candidate");
    let comparison = compare_metric_values(Some(&baseline), Some(&candidate));
    assert_eq!(comparison.status, MetricStatus::Inconclusive);
}

#[test]
fn sparse_or_noisy_timing_evidence_is_inconclusive_while_deterministic_metrics_compare() {
    let latency = definition(
        "sparse_latency",
        MetricUnit::Nanoseconds,
        MetricDirection::LowerIsBetter,
        MetricTolerance::noisy(0.05),
    );
    let baseline = MetricValue::from_value(latency.clone(), 100.0).expect("baseline");
    let candidate = MetricValue::from_value(latency.clone(), 10.0).expect("candidate");
    let comparison = compare_metric_values(Some(&baseline), Some(&candidate));
    assert_eq!(comparison.status, MetricStatus::Inconclusive);
    assert!(
        comparison
            .explanation
            .as_deref()
            .is_some_and(|text| text.contains("observation"))
    );

    let noisy_baseline =
        MetricValue::from_samples(latency.clone(), &[60.0, 100.0, 140.0, 80.0, 100.0])
            .expect("baseline");
    let noisy_candidate =
        MetricValue::from_samples(latency, &[6.0, 10.0, 14.0, 8.0, 10.0]).expect("candidate");
    let comparison = compare_metric_values(Some(&noisy_baseline), Some(&noisy_candidate));
    assert_eq!(comparison.status, MetricStatus::Inconclusive);
    assert!(
        comparison
            .explanation
            .as_deref()
            .is_some_and(|text| text.contains("reliability limit"))
    );

    let deterministic = deterministic_definition(
        "deterministic_layout",
        MetricUnit::Bytes,
        MetricDirection::LowerIsBetter,
    );
    let baseline = MetricValue::from_value(deterministic.clone(), 16.0).expect("baseline");
    let candidate = MetricValue::from_value(deterministic, 8.0).expect("candidate");
    assert_eq!(
        compare_metric_values(Some(&baseline), Some(&candidate)).status,
        MetricStatus::Improved
    );
}

#[test]
fn performance_tolerance_does_not_override_reliability() {
    let latency = definition(
        "noisy_latency",
        MetricUnit::Nanoseconds,
        MetricDirection::LowerIsBetter,
        MetricTolerance::noisy(0.50),
    );
    let baseline = MetricValue::from_samples(latency.clone(), &[80.0, 100.0, 120.0, 90.0, 110.0])
        .expect("baseline");
    let candidate =
        MetricValue::from_samples(latency, &[70.0, 90.0, 110.0, 80.0, 100.0]).expect("candidate");
    // Difference is inside the wide performance tolerance, so it is unchanged.
    assert_eq!(
        compare_metric_values(Some(&baseline), Some(&candidate)).status,
        MetricStatus::Unchanged
    );
}
