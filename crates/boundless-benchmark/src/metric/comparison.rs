use std::fmt;

use serde::{Deserialize, Serialize};

use super::definition::{MetricDirection, MetricReliability, MetricTolerance, MetricUnit};
use super::summary::{MetricSummary, MetricValue};

/// Minimum timing observations for a change to be classified as significant.
pub const MIN_TIMING_SAMPLES: u64 = 3;
/// Maximum relative standard error allowed for a significant timing change.
pub const MAX_TIMING_RELATIVE_STANDARD_ERROR: f64 = 0.10;

/// Classification of one metric comparison.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MetricStatus {
    /// Change exceeds thresholds in the preferred direction.
    Improved,
    /// Change exceeds thresholds in the unfavorable direction.
    Regressed,
    /// Difference is within the configured tolerance.
    Unchanged,
    /// Definitions differ in ways that prevent comparison.
    NotComparable,
    /// One or both observations are missing.
    Unavailable,
    /// Difference does not clear the statistical noise guard.
    Inconclusive,
    /// A change was detected for a metric without a preferred direction.
    Informational,
}

impl MetricStatus {
    /// Return the stable lowercase label used by JSON and Markdown.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Improved => "improved",
            Self::Regressed => "regressed",
            Self::Unchanged => "unchanged",
            Self::NotComparable => "not_comparable",
            Self::Unavailable => "unavailable",
            Self::Inconclusive => "inconclusive",
            Self::Informational => "informational",
        }
    }
}

impl fmt::Display for MetricStatus {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(self.as_str())
    }
}

/// Result of comparing one metric between a baseline and a candidate.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MetricComparison {
    /// Identifier used to match the metric across checkpoints.
    pub metric_id: String,
    /// Human readable metric name.
    pub name: String,
    /// Unit of the summaries and absolute differences.
    pub unit: MetricUnit,
    /// Preferred direction of change, if any.
    pub direction: MetricDirection,
    /// Reference observation summary, if available.
    pub baseline: Option<MetricSummary>,
    /// Candidate observation summary, if available.
    pub candidate: Option<MetricSummary>,
    /// Candidate minus baseline in the declared unit, if comparable.
    pub absolute_difference: Option<f64>,
    /// Difference as a percentage of baseline; absent for a zero baseline.
    pub percent_difference: Option<f64>,
    /// Thresholds used to classify this metric.
    pub tolerance: MetricTolerance,
    /// Combined standard error scaled by the confidence multiplier, if applicable.
    pub noise_uncertainty: Option<f64>,
    /// Classification of the comparison.
    pub status: MetricStatus,
    /// Optional explanation of the classification or missing data.
    pub explanation: Option<String>,
}

/// Compare a baseline and candidate observation of the same metric.
///
/// Missing values produce `Unavailable`. Incompatible units, directions,
/// tolerances, parameters, methodologies, or instrumentation produce
/// `NotComparable` and omit deltas. A difference must clear both absolute and
/// relative tolerances and the configured combined standard-error guard before
/// it is classified as an improvement or regression.
pub fn compare_metric_values(
    baseline: Option<&MetricValue>,
    candidate: Option<&MetricValue>,
) -> MetricComparison {
    let template = candidate.or(baseline);
    let (metric_id, name, unit, direction, tolerance) = match template {
        Some(value) => (
            value.definition.id.clone(),
            value.definition.name.clone(),
            value.definition.unit.clone(),
            value.definition.direction,
            value.definition.tolerance,
        ),
        None => (
            "unknown".to_owned(),
            "Unknown metric".to_owned(),
            MetricUnit::Custom("unknown".to_owned()),
            MetricDirection::Neutral,
            MetricTolerance::exact(),
        ),
    };
    let incompatibilities = match (baseline, candidate) {
        (Some(baseline), Some(candidate)) => baseline
            .definition
            .comparability_differences(&candidate.definition),
        _ => Vec::new(),
    };
    let baseline_summary = baseline.map(|value| value.summary.clone());
    let candidate_summary = candidate.map(|value| value.summary.clone());
    if baseline.is_none() || candidate.is_none() {
        return MetricComparison {
            metric_id,
            name,
            unit,
            direction,
            baseline: baseline_summary,
            candidate: candidate_summary,
            absolute_difference: None,
            percent_difference: None,
            tolerance,
            noise_uncertainty: None,
            status: MetricStatus::Unavailable,
            explanation: Some(if baseline.is_none() {
                "baseline observation is unavailable".to_owned()
            } else {
                "candidate observation is unavailable".to_owned()
            }),
        };
    }
    let baseline_value = baseline.expect("checked above");
    let candidate_value = candidate.expect("checked above");
    if !incompatibilities.is_empty() {
        return MetricComparison {
            metric_id,
            name,
            unit,
            direction,
            baseline: baseline_summary,
            candidate: candidate_summary,
            absolute_difference: None,
            percent_difference: None,
            tolerance,
            noise_uncertainty: None,
            status: MetricStatus::NotComparable,
            explanation: Some(incompatibilities.join("; ")),
        };
    }
    let baseline_mean = baseline_value.summary.value;
    let candidate_mean = candidate_value.summary.value;
    let absolute = candidate_mean - baseline_mean;
    let percent = if baseline_mean == 0.0 {
        None
    } else {
        Some(absolute / baseline_mean * 100.0)
    };
    let relative = if baseline_mean != 0.0 {
        (absolute / baseline_mean).abs()
    } else if candidate_mean != 0.0 {
        f64::INFINITY
    } else {
        0.0
    };
    let outside_tolerance = absolute.abs() > tolerance.absolute && relative > tolerance.relative;
    if !outside_tolerance {
        return MetricComparison {
            metric_id,
            name,
            unit,
            direction,
            baseline: baseline_summary,
            candidate: candidate_summary,
            absolute_difference: Some(absolute),
            percent_difference: percent,
            tolerance,
            noise_uncertainty: noise_uncertainty(baseline_value, candidate_value, tolerance),
            status: MetricStatus::Unchanged,
            explanation: Some("difference is within the configured tolerance".to_owned()),
        };
    }
    if let Some(reason) = reliability_issue(baseline_value, candidate_value) {
        return MetricComparison {
            metric_id,
            name,
            unit,
            direction,
            baseline: baseline_summary,
            candidate: candidate_summary,
            absolute_difference: Some(absolute),
            percent_difference: percent,
            tolerance,
            noise_uncertainty: noise_uncertainty(baseline_value, candidate_value, tolerance),
            status: MetricStatus::Inconclusive,
            explanation: Some(reason),
        };
    }
    let uncertainty = noise_uncertainty(baseline_value, candidate_value, tolerance);
    if let Some(uncertainty) = uncertainty
        && absolute.abs() <= uncertainty
    {
        return MetricComparison {
            metric_id,
            name,
            unit,
            direction,
            baseline: baseline_summary,
            candidate: candidate_summary,
            absolute_difference: Some(absolute),
            percent_difference: percent,
            tolerance,
            noise_uncertainty: Some(uncertainty),
            status: MetricStatus::Inconclusive,
            explanation: Some(
                "observed difference does not exceed the combined standard-error guard".to_owned(),
            ),
        };
    }
    let status = match direction {
        MetricDirection::Neutral => MetricStatus::Informational,
        _ => {
            let better = direction.improvement_delta(absolute) > 0.0;
            if better {
                MetricStatus::Improved
            } else {
                MetricStatus::Regressed
            }
        }
    };
    MetricComparison {
        metric_id,
        name,
        unit,
        direction,
        baseline: baseline_summary,
        candidate: candidate_summary,
        absolute_difference: Some(absolute),
        percent_difference: percent,
        tolerance,
        noise_uncertainty: uncertainty,
        status,
        explanation: match status {
            MetricStatus::Improved => Some("candidate improves the declared direction".to_owned()),
            MetricStatus::Regressed => Some("candidate worsens the declared direction".to_owned()),
            MetricStatus::Informational => {
                Some("direction is informational; no regression polarity is declared".to_owned())
            }
            _ => None,
        },
    }
}

/// Judge whether timing evidence is precise enough to support a performance
/// claim. This is deliberately separate from the performance tolerance: a
/// large observed difference in a noisy or very small sample remains
/// inconclusive rather than becoming a regression.
fn reliability_issue(baseline: &MetricValue, candidate: &MetricValue) -> Option<String> {
    if baseline.definition.comparability.reliability == MetricReliability::Deterministic
        || !baseline.definition.comparability.mode.is_timing()
    {
        return None;
    }
    for (label, value) in [("baseline", baseline), ("candidate", candidate)] {
        if value.summary.sample_count < MIN_TIMING_SAMPLES {
            return Some(format!(
                "{label} has {} observation(s); at least {MIN_TIMING_SAMPLES} are required for a timing comparison",
                value.summary.sample_count
            ));
        }
        if let Some(record) = &value.sampling
            && !record.reached_minimum()
        {
            return Some(format!(
                "{label} stopped after {} of {} required adaptive samples ({:?})",
                record.samples_taken, record.min_samples, record.stop_reason
            ));
        }
        if let Some(error) = value.relative_standard_error()
            && error > MAX_TIMING_RELATIVE_STANDARD_ERROR
        {
            return Some(format!(
                "{label} relative standard error {:.1}% exceeds the {:.1}% reliability limit",
                error * 100.0,
                MAX_TIMING_RELATIVE_STANDARD_ERROR * 100.0
            ));
        }
    }
    None
}

fn noise_uncertainty(
    baseline: &MetricValue,
    candidate: &MetricValue,
    tolerance: MetricTolerance,
) -> Option<f64> {
    if tolerance.confidence_multiplier <= 0.0 {
        return None;
    }
    let baseline_error = baseline.summary.standard_error();
    let candidate_error = candidate.summary.standard_error();
    if baseline_error == 0.0 && candidate_error == 0.0 {
        return None;
    }
    Some(
        tolerance.confidence_multiplier
            * (baseline_error * baseline_error + candidate_error * candidate_error).sqrt(),
    )
}
