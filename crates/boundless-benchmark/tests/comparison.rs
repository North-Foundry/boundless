mod support;

use boundless_benchmark::comparison::compare_runs;
use boundless_benchmark::comparison::{ComparisonStatus, MetricStatus};
use boundless_benchmark::config::{PolicyMode, RegressionPolicy};
use boundless_benchmark::results::ResultStatus;
use support::{definition, measurement, run};

fn policy(mode: PolicyMode) -> RegressionPolicy {
    RegressionPolicy {
        mode,
        ..RegressionPolicy::default()
    }
}

#[test]
fn detects_faster_candidate() {
    let baseline = run(
        "baseline",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let candidate = run(
        "candidate",
        definition(measurement("mathematics.vector", 800, 2, 2_500_000.0)),
    );
    let comparison = compare_runs(&baseline, &candidate, &policy(PolicyMode::Warn), false);
    assert_eq!(comparison.definitions[0].status, ComparisonStatus::Improved);
    assert_eq!(comparison.improved, 1);
    assert!(!comparison.blocking);
}

#[test]
fn detects_slower_candidate_and_strict_blocking() {
    let baseline = run(
        "baseline",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let candidate = run(
        "candidate",
        definition(measurement("mathematics.vector", 1_300, 4, 1_000_000.0)),
    );
    let warn = compare_runs(&baseline, &candidate, &policy(PolicyMode::Warn), false);
    assert_eq!(warn.definitions[0].status, ComparisonStatus::Regressed);
    assert!(!warn.blocking);
    let strict = compare_runs(&baseline, &candidate, &policy(PolicyMode::Strict), false);
    assert!(strict.blocking);
}

#[test]
fn keeps_changes_within_tolerance_unchanged() {
    let baseline = run(
        "baseline",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let candidate = run(
        "candidate",
        definition(measurement("mathematics.vector", 1_010, 3, 2_000_000.0)),
    );
    let comparison = compare_runs(&baseline, &candidate, &policy(PolicyMode::Strict), false);
    assert_eq!(
        comparison.definitions[0].status,
        ComparisonStatus::Unchanged
    );
    assert!(!comparison.blocking);
}

#[test]
fn allocation_growth_from_zero_is_a_regression() {
    let baseline = run(
        "baseline",
        definition(measurement("mathematics.vector", 1_000, 0, 2_000_000.0)),
    );
    let candidate = run(
        "candidate",
        definition(measurement("mathematics.vector", 1_000, 1, 2_000_000.0)),
    );
    let comparison = compare_runs(&baseline, &candidate, &policy(PolicyMode::Strict), false);
    let allocation = comparison.definitions[0]
        .metrics
        .iter()
        .find(|metric| metric.metric == "allocations_per_operation")
        .expect("allocation metric");
    assert_eq!(allocation.percent_difference, None);
    assert_eq!(allocation.status, MetricStatus::Regressed);
    assert_eq!(allocation.absolute_difference, Some(1.0));
}

#[test]
fn throughput_decrease_is_a_regression() {
    let baseline = run(
        "baseline",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let candidate = run(
        "candidate",
        definition(measurement("mathematics.vector", 1_000, 3, 1_000_000.0)),
    );
    let comparison = compare_runs(&baseline, &candidate, &policy(PolicyMode::Warn), false);
    assert_eq!(
        comparison.definitions[0].status,
        ComparisonStatus::Regressed
    );
}

#[test]
fn reports_new_and_missing_workloads() {
    let baseline = run(
        "baseline",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let candidate = run(
        "candidate",
        definition(measurement("mathematics.point", 1_000, 3, 2_000_000.0)),
    );
    let comparison = compare_runs(&baseline, &candidate, &policy(PolicyMode::Warn), false);
    assert!(
        comparison
            .definitions
            .iter()
            .any(|definition| definition.status == ComparisonStatus::New)
    );
    assert!(
        comparison
            .definitions
            .iter()
            .any(|definition| definition.status == ComparisonStatus::Missing)
    );
}

#[test]
fn reports_incompatible_environment_and_version() {
    let baseline = run(
        "baseline",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let mut candidate = run(
        "candidate",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    candidate.environment.id = "different-machine".to_owned();
    let comparison = compare_runs(&baseline, &candidate, &policy(PolicyMode::Warn), false);
    assert_eq!(
        comparison.definitions[0].status,
        ComparisonStatus::Incompatible
    );
    let allowed = compare_runs(&baseline, &candidate, &policy(PolicyMode::Warn), true);
    assert_ne!(
        allowed.definitions[0].status,
        ComparisonStatus::Incompatible
    );

    let mut changed = run(
        "changed",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    changed.definitions[0].workload_version = 2;
    changed.definitions[0].checkpoints[0]
        .measurement
        .as_mut()
        .expect("measurement")
        .workload_version = 2;
    let comparison = compare_runs(&baseline, &changed, &policy(PolicyMode::Warn), false);
    assert_eq!(
        comparison.definitions[0].status,
        ComparisonStatus::Incompatible
    );
}

#[test]
fn failed_candidate_is_never_an_improvement() {
    let baseline = run(
        "baseline",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let mut candidate_definition =
        definition(measurement("mathematics.vector", 100, 0, 100_000_000.0));
    let measurement = candidate_definition.checkpoints[0]
        .measurement
        .as_mut()
        .expect("measurement");
    measurement.status = ResultStatus::Failed;
    measurement.error = Some("correctness failed".to_owned());
    let candidate = run("candidate", candidate_definition);
    let comparison = compare_runs(&baseline, &candidate, &policy(PolicyMode::Warn), false);
    assert_eq!(comparison.definitions[0].status, ComparisonStatus::Failed);
    assert_eq!(comparison.failed, 1);
    assert!(comparison.blocking);
}

#[test]
fn cross_environment_comparisons_are_descriptive_only() {
    let baseline = run(
        "baseline",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let mut candidate = run(
        "candidate",
        definition(measurement("mathematics.vector", 2_000, 8, 500_000.0)),
    );
    candidate.environment.id = "other-machine".to_owned();
    let comparison = compare_runs(&baseline, &candidate, &policy(PolicyMode::Strict), true);
    assert_eq!(
        comparison.definitions[0].status,
        ComparisonStatus::Regressed
    );
    assert!(!comparison.blocking);
}
