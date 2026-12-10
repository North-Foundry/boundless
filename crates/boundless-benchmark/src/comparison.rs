//! Historical checkpoint and run-to-run comparison with configurable policy.

use serde::{Deserialize, Serialize};

use crate::config::{PolicyMode, RegressionPolicy, Threshold, metric_keys};
use crate::environment::CompatibilityReason;
use crate::results::{
    BenchmarkResult, BenchmarkRun, CheckpointResult, CheckpointStatus, DefinitionResult,
    ResultStatus,
};

/// Metric direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MetricDirection {
    LowerIsBetter,
    HigherIsBetter,
}

impl MetricDirection {
    fn is_regression(self, delta: f64) -> bool {
        match self {
            Self::LowerIsBetter => delta > 0.0,
            Self::HigherIsBetter => delta < 0.0,
        }
    }

    fn improvement_delta(self, delta: f64) -> f64 {
        match self {
            Self::LowerIsBetter => -delta,
            Self::HigherIsBetter => delta,
        }
    }
}

/// One comparable metric value.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MetricDelta {
    pub metric: String,
    pub direction: MetricDirection,
    pub baseline: Option<f64>,
    pub candidate: Option<f64>,
    pub absolute_difference: Option<f64>,
    pub percent_difference: Option<f64>,
    pub threshold: Threshold,
    pub status: MetricStatus,
}

/// Outcome of one metric comparison.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MetricStatus {
    Improved,
    Unchanged,
    Regressed,
    Insufficient,
}

/// One checkpoint row compared with its preceding comparable row.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CheckpointComparison {
    pub checkpoint: String,
    pub commit: Option<String>,
    pub annotation: Option<String>,
    pub measurement_status: CheckpointStatus,
    pub metrics: Vec<MetricDelta>,
    pub first_metrics: Vec<MetricDelta>,
    pub versus_previous: Option<String>,
    pub versus_first: Option<String>,
    pub error: Option<String>,
}

/// Ordered comparison of all checkpoints for one definition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DefinitionComparison {
    pub file: String,
    pub title: String,
    pub checkpoints: Vec<CheckpointComparison>,
}

/// Comparison of two runs, typically BASE and HEAD.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunComparison {
    pub baseline_run_id: String,
    pub candidate_run_id: String,
    pub policy_mode: PolicyMode,
    pub environment_compatible: bool,
    #[serde(default)]
    pub environment_mismatches: Vec<CompatibilityReason>,
    pub definitions: Vec<DefinitionRunComparison>,
    pub improved: usize,
    pub regressed: usize,
    pub unchanged: usize,
    pub incompatible: usize,
    pub new: usize,
    pub missing: usize,
    pub insufficient: usize,
    pub unsupported: usize,
    pub failed: usize,
    pub blocking: bool,
}

/// Comparison of one workload across two runs.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DefinitionRunComparison {
    pub file: String,
    pub title: String,
    pub status: ComparisonStatus,
    pub metrics: Vec<MetricDelta>,
    pub error: Option<String>,
}

/// Overall comparison status for one workload.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ComparisonStatus {
    Improved,
    Unchanged,
    Regressed,
    New,
    Missing,
    Incompatible,
    Insufficient,
    Failed,
    Unsupported,
}

/**
 * Compare every checkpoint in one definition against the preceding comparable
 * checkpoint and the first comparable checkpoint.
 */
pub fn compare_checkpoint_history(
    definition: &DefinitionResult,
    policy: &RegressionPolicy,
) -> DefinitionComparison {
    let comparable: Vec<&CheckpointResult> = definition
        .checkpoints
        .iter()
        .filter(|checkpoint| checkpoint.status == CheckpointStatus::Measured)
        .collect();
    let first = comparable.first().and_then(|checkpoint| {
        checkpoint
            .measurement
            .as_ref()
            .map(|measurement| (checkpoint.name.clone(), measurement))
    });
    let mut rows = Vec::with_capacity(definition.checkpoints.len());
    let mut previous: Option<(String, &BenchmarkResult)> = None;
    for checkpoint in &definition.checkpoints {
        let mut metrics = Vec::new();
        let mut first_metrics = Vec::new();
        if let Some(measurement) = &checkpoint.measurement {
            if let Some((_name, previous_measurement)) = &previous {
                metrics.extend(compare_measurements(
                    previous_measurement,
                    measurement,
                    definition,
                    policy,
                ));
            }
            if let Some((name, _first_measurement)) = &first
                && name != &checkpoint.name
            {
                first_metrics =
                    compare_measurements(_first_measurement, measurement, definition, policy);
            }
            previous = Some((checkpoint.name.clone(), measurement));
        } else {
            previous = None;
        }
        rows.push(CheckpointComparison {
            checkpoint: checkpoint.name.clone(),
            commit: checkpoint.resolved_commit.clone(),
            annotation: checkpoint.annotation.clone(),
            measurement_status: checkpoint.status,
            metrics,
            first_metrics,
            versus_previous: previous.as_ref().map(|(name, _)| name.clone()),
            versus_first: first.as_ref().map(|(name, _)| name.clone()),
            error: checkpoint.error.clone(),
        });
    }
    DefinitionComparison {
        file: definition.file.clone(),
        title: definition.title.clone(),
        checkpoints: rows,
    }
}

/**
 * Compare two runs by workload identity, normalized parameters, measurement
 * configuration, and environment compatibility.
 */
pub fn compare_runs(
    baseline: &BenchmarkRun,
    candidate: &BenchmarkRun,
    policy: &RegressionPolicy,
    allow_cross_environment: bool,
) -> RunComparison {
    let compatibility = baseline
        .environment
        .compatibility_with(&candidate.environment);
    let environment_compatible = compatibility.is_compatible();
    let mut definitions = Vec::new();
    let mut improved = 0;
    let mut regressed = 0;
    let mut unchanged = 0;
    let mut incompatible = 0;
    let mut new = 0;
    let mut missing = 0;
    let mut insufficient = 0;
    let mut unsupported = 0;
    let mut failed = 0;
    let mut blocking = false;

    for candidate_definition in &candidate.definitions {
        let baseline_definition = baseline.definitions.iter().find(|definition| {
            definition.workload_id == candidate_definition.workload_id
                && definition.parameters == candidate_definition.parameters
        });
        let Some(baseline_definition) = baseline_definition else {
            definitions.push(DefinitionRunComparison {
                file: candidate_definition.file.clone(),
                title: candidate_definition.title.clone(),
                status: ComparisonStatus::New,
                metrics: Vec::new(),
                error: None,
            });
            new += 1;
            continue;
        };
        if baseline_definition.workload_version != candidate_definition.workload_version {
            definitions.push(DefinitionRunComparison {
                file: candidate_definition.file.clone(),
                title: candidate_definition.title.clone(),
                status: ComparisonStatus::Incompatible,
                metrics: Vec::new(),
                error: Some("workload version differs".to_owned()),
            });
            incompatible += 1;
            continue;
        }
        if candidate_definition.measurement.settings.logical_tick_ns
            != baseline_definition.measurement.settings.logical_tick_ns
            || candidate_definition
                .measurement
                .settings
                .execution_budget_ns
                != baseline_definition.measurement.settings.execution_budget_ns
            || candidate_definition.measurement.settings.warmup_operations
                != baseline_definition.measurement.settings.warmup_operations
            || candidate_definition.measurement.settings.iterations
                != baseline_definition.measurement.settings.iterations
            || candidate_definition.measurement.settings.repetitions
                != baseline_definition.measurement.settings.repetitions
            || candidate_definition.measurement.settings.batch_size
                != baseline_definition.measurement.settings.batch_size
            || candidate_definition.measurement.settings.seed
                != baseline_definition.measurement.settings.seed
        {
            definitions.push(DefinitionRunComparison {
                file: candidate_definition.file.clone(),
                title: candidate_definition.title.clone(),
                status: ComparisonStatus::Incompatible,
                metrics: Vec::new(),
                error: Some("measurement configuration differs".to_owned()),
            });
            incompatible += 1;
            continue;
        }
        if !environment_compatible && !allow_cross_environment {
            definitions.push(DefinitionRunComparison {
                file: candidate_definition.file.clone(),
                title: candidate_definition.title.clone(),
                status: ComparisonStatus::Incompatible,
                metrics: Vec::new(),
                error: Some("environments are not compatible".to_owned()),
            });
            incompatible += 1;
            continue;
        }
        let baseline_measurement = last_measurement(baseline_definition);
        let candidate_measurement = last_measurement(candidate_definition);
        match (baseline_measurement, candidate_measurement) {
            (Some(_), None) => {
                let status = if last_checkpoint(candidate_definition)
                    .is_some_and(|checkpoint| checkpoint.status == CheckpointStatus::Unsupported)
                {
                    ComparisonStatus::Unsupported
                } else {
                    ComparisonStatus::Failed
                };
                definitions.push(DefinitionRunComparison {
                    file: candidate_definition.file.clone(),
                    title: candidate_definition.title.clone(),
                    status,
                    metrics: Vec::new(),
                    error: Some("candidate checkpoint failed or is unsupported".to_owned()),
                });
                if status == ComparisonStatus::Failed {
                    failed += 1;
                    blocking = true;
                } else {
                    unsupported += 1;
                }
            }
            (None, _) => {
                let status = if last_checkpoint(baseline_definition)
                    .is_some_and(|checkpoint| checkpoint.status == CheckpointStatus::Unsupported)
                {
                    ComparisonStatus::Unsupported
                } else {
                    ComparisonStatus::Insufficient
                };
                definitions.push(DefinitionRunComparison {
                    file: candidate_definition.file.clone(),
                    title: candidate_definition.title.clone(),
                    status,
                    metrics: Vec::new(),
                    error: Some("baseline checkpoint has no measurement".to_owned()),
                });
                if status == ComparisonStatus::Unsupported {
                    unsupported += 1;
                } else {
                    insufficient += 1;
                }
            }
            (Some(baseline_measurement), Some(candidate_measurement)) => {
                if baseline_measurement.status == ResultStatus::Failed
                    || candidate_measurement.status == ResultStatus::Failed
                {
                    definitions.push(DefinitionRunComparison {
                        file: candidate_definition.file.clone(),
                        title: candidate_definition.title.clone(),
                        status: ComparisonStatus::Failed,
                        metrics: Vec::new(),
                        error: Some("correctness verification failed".to_owned()),
                    });
                    failed += 1;
                    blocking = true;
                    continue;
                }
                let metrics = compare_measurements(
                    baseline_measurement,
                    candidate_measurement,
                    candidate_definition,
                    policy,
                );
                let status = overall_status(&metrics);
                match status {
                    ComparisonStatus::Improved => improved += 1,
                    ComparisonStatus::Regressed => {
                        regressed += 1;
                        if policy.mode == PolicyMode::Strict {
                            blocking = true;
                        }
                    }
                    ComparisonStatus::Unchanged => unchanged += 1,
                    ComparisonStatus::Insufficient => insufficient += 1,
                    _ => {}
                }
                definitions.push(DefinitionRunComparison {
                    file: candidate_definition.file.clone(),
                    title: candidate_definition.title.clone(),
                    status,
                    metrics,
                    error: None,
                });
            }
        }
    }

    for baseline_definition in &baseline.definitions {
        if !candidate.definitions.iter().any(|definition| {
            definition.workload_id == baseline_definition.workload_id
                && definition.parameters == baseline_definition.parameters
        }) {
            definitions.push(DefinitionRunComparison {
                file: baseline_definition.file.clone(),
                title: baseline_definition.title.clone(),
                status: ComparisonStatus::Missing,
                metrics: Vec::new(),
                error: None,
            });
            missing += 1;
        }
    }

    if !environment_compatible {
        // Cross-environment numbers are descriptive only and never form a
        // trusted regression decision, even under strict policy.
        blocking = false;
    }
    RunComparison {
        baseline_run_id: baseline.run_id.clone(),
        candidate_run_id: candidate.run_id.clone(),
        policy_mode: policy.mode,
        environment_compatible,
        environment_mismatches: compatibility.reasons().to_vec(),
        definitions,
        improved,
        regressed,
        unchanged,
        incompatible,
        new,
        missing,
        insufficient,
        unsupported,
        failed,
        blocking,
    }
}

fn last_measurement(definition: &DefinitionResult) -> Option<&BenchmarkResult> {
    definition
        .checkpoints
        .iter()
        .rev()
        .find_map(|checkpoint| checkpoint.measurement.as_ref())
}

fn last_checkpoint(definition: &DefinitionResult) -> Option<&CheckpointResult> {
    definition.checkpoints.last()
}

fn compare_measurements(
    baseline: &BenchmarkResult,
    candidate: &BenchmarkResult,
    definition: &DefinitionResult,
    policy: &RegressionPolicy,
) -> Vec<MetricDelta> {
    let category = &definition
        .workload_id
        .split('.')
        .next()
        .unwrap_or("unknown");
    let benchmark = &definition.workload_id;
    let mut metrics = Vec::new();
    let mut push = |metric: &str,
                    direction: MetricDirection,
                    baseline_value: Option<f64>,
                    candidate_value: Option<f64>| {
        if baseline_value.is_some() || candidate_value.is_some() {
            let threshold = policy.threshold(metric, category, benchmark);
            metrics.push(metric_delta(
                metric,
                direction,
                baseline_value,
                candidate_value,
                threshold,
            ));
        }
    };
    push(
        metric_keys::LATENCY_MEDIAN,
        MetricDirection::LowerIsBetter,
        baseline
            .latency
            .as_ref()
            .map(|latency| latency.median_ns as f64),
        candidate
            .latency
            .as_ref()
            .map(|latency| latency.median_ns as f64),
    );
    push(
        metric_keys::LATENCY_P95,
        MetricDirection::LowerIsBetter,
        baseline
            .latency
            .as_ref()
            .and_then(|latency| latency.p95_ns)
            .map(|value| value as f64),
        candidate
            .latency
            .as_ref()
            .and_then(|latency| latency.p95_ns)
            .map(|value| value as f64),
    );
    push(
        metric_keys::LATENCY_P99,
        MetricDirection::LowerIsBetter,
        baseline
            .latency
            .as_ref()
            .and_then(|latency| latency.p99_ns)
            .map(|value| value as f64),
        candidate
            .latency
            .as_ref()
            .and_then(|latency| latency.p99_ns)
            .map(|value| value as f64),
    );
    push(
        metric_keys::THROUGHPUT,
        MetricDirection::HigherIsBetter,
        baseline
            .throughput
            .as_ref()
            .map(|value| value.operations_per_second),
        candidate
            .throughput
            .as_ref()
            .map(|value| value.operations_per_second),
    );
    push(
        metric_keys::ALLOCATIONS,
        MetricDirection::LowerIsBetter,
        baseline.allocations_per_operation(),
        candidate.allocations_per_operation(),
    );
    push(
        metric_keys::BUDGET_OVERRUNS,
        MetricDirection::LowerIsBetter,
        baseline.budget.as_ref().map(|budget| budget.overrun_ratio),
        candidate.budget.as_ref().map(|budget| budget.overrun_ratio),
    );
    metrics
}

fn metric_delta(
    metric: &str,
    direction: MetricDirection,
    baseline: Option<f64>,
    candidate: Option<f64>,
    threshold: Threshold,
) -> MetricDelta {
    let (status, absolute, percent) = match (baseline, candidate) {
        (Some(baseline), Some(candidate)) if baseline.is_finite() && candidate.is_finite() => {
            let absolute = candidate - baseline;
            let percent = (baseline != 0.0).then(|| absolute / baseline * 100.0);
            let status = classify(direction, absolute, percent, threshold);
            (status, Some(absolute), percent)
        }
        (Some(baseline), Some(candidate)) if baseline == candidate => {
            (MetricStatus::Unchanged, Some(0.0), None)
        }
        (Some(_), Some(_)) => (MetricStatus::Insufficient, None, None),
        (None, Some(_)) => (MetricStatus::Insufficient, None, None),
        (Some(_), None) => (MetricStatus::Insufficient, None, None),
        (None, None) => (MetricStatus::Insufficient, None, None),
    };
    MetricDelta {
        metric: metric.to_owned(),
        direction,
        baseline,
        candidate,
        absolute_difference: absolute,
        percent_difference: percent,
        threshold,
        status,
    }
}

fn classify(
    direction: MetricDirection,
    absolute: f64,
    percent: Option<f64>,
    threshold: Threshold,
) -> MetricStatus {
    if !direction.is_regression(absolute) && absolute == 0.0 {
        return MetricStatus::Unchanged;
    }
    let worse_magnitude = direction.improvement_delta(absolute);
    if worse_magnitude > 0.0 {
        // Candidate is better by this magnitude.
        let relative = percent.map(f64::abs).unwrap_or(f64::INFINITY);
        if worse_magnitude > threshold.absolute && relative > threshold.relative * 100.0 {
            return MetricStatus::Improved;
        }
        return MetricStatus::Unchanged;
    }
    let deterioration = -worse_magnitude;
    let relative = percent.map(f64::abs).unwrap_or(f64::INFINITY);
    if deterioration > threshold.absolute && relative > threshold.relative * 100.0 {
        MetricStatus::Regressed
    } else {
        MetricStatus::Unchanged
    }
}

fn overall_status(metrics: &[MetricDelta]) -> ComparisonStatus {
    if metrics
        .iter()
        .any(|metric| metric.status == MetricStatus::Regressed)
    {
        ComparisonStatus::Regressed
    } else if metrics
        .iter()
        .any(|metric| metric.status == MetricStatus::Improved)
    {
        ComparisonStatus::Improved
    } else if metrics.is_empty()
        || metrics
            .iter()
            .any(|metric| metric.status == MetricStatus::Insufficient)
    {
        ComparisonStatus::Insufficient
    } else {
        ComparisonStatus::Unchanged
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies_lower_and_higher_is_better() {
        let threshold = Threshold {
            relative: 0.10,
            absolute: 50.0,
        };
        assert_eq!(
            classify(MetricDirection::LowerIsBetter, 100.0, Some(50.0), threshold),
            MetricStatus::Regressed
        );
        assert_eq!(
            classify(MetricDirection::LowerIsBetter, 10.0, Some(5.0), threshold),
            MetricStatus::Unchanged
        );
        assert_eq!(
            classify(
                MetricDirection::LowerIsBetter,
                -100.0,
                Some(-50.0),
                threshold
            ),
            MetricStatus::Improved
        );
        assert_eq!(
            classify(
                MetricDirection::HigherIsBetter,
                -100.0,
                Some(-50.0),
                threshold
            ),
            MetricStatus::Regressed
        );
    }

    #[test]
    fn handles_zero_baselines_without_infinity() {
        let threshold = Threshold {
            relative: 0.0,
            absolute: 0.0,
        };
        let delta = metric_delta(
            "allocations_per_operation",
            MetricDirection::LowerIsBetter,
            Some(0.0),
            Some(1.0),
            threshold,
        );
        assert_eq!(delta.percent_difference, None);
        assert_eq!(delta.status, MetricStatus::Regressed);
        assert_eq!(delta.absolute_difference, Some(1.0));
    }
}
