//! Latency statistics and execution-budget analysis.
//!
//! Percentiles use the nearest-rank definition. For a sample count `n` and
//! percentile `p`, the rank is `ceil(p / 100 * n)`, clamped to `[1, n]`, and
//! the reported value is the sample at zero-based index `rank - 1` in sorted
//! order. No interpolation is performed and outliers are retained.

use serde::{Deserialize, Serialize};
use thiserror::Error;

/// The minimum sample count needed before a percentile is reported.
const MIN_SAMPLES_P90: u64 = 10;
const MIN_SAMPLES_P95: u64 = 20;
const MIN_SAMPLES_P99: u64 = 100;
const MIN_SAMPLES_P999: u64 = 1_000;

/// An invalid statistics or budget request.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum StatisticsError {
    /// No latency samples were supplied.
    #[error("latency statistics require at least one sample")]
    EmptySamples,
    /// A budget of zero cannot describe a meaningful bound.
    #[error("an execution budget must be positive")]
    ZeroBudget,
    /// The sample count could not be represented on this platform.
    #[error("sample count {0} is not representable")]
    SampleCountOverflow(u64),
}

/// Summary of individual-operation wall-clock latencies in nanoseconds.
///
/// High percentiles are `None` when the sample count is too small to report
/// them meaningfully under the nearest-rank policy. `max_observed_ns` is an
/// observation, never a proven worst-case execution time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LatencyStatistics {
    pub sample_count: u64,
    pub min_ns: u64,
    pub mean_ns: f64,
    pub stddev_ns: f64,
    pub median_ns: u64,
    pub p90_ns: Option<u64>,
    pub p95_ns: Option<u64>,
    pub p99_ns: Option<u64>,
    pub p999_ns: Option<u64>,
    pub max_observed_ns: u64,
}

/// Execution-budget utilization derived from a latency summary.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BudgetSummary {
    pub limit_ns: u64,
    pub overrun_count: u64,
    pub overrun_ratio: f64,
    pub p50_utilization_percent: f64,
    pub p95_utilization_percent: Option<f64>,
    pub p99_utilization_percent: Option<f64>,
    pub p999_utilization_percent: Option<f64>,
    pub max_utilization_percent: f64,
    pub p50_remaining_ns: u64,
    pub p95_remaining_ns: Option<u64>,
    pub p99_remaining_ns: Option<u64>,
    pub p999_remaining_ns: Option<u64>,
    pub max_remaining_ns: u64,
}

/**
 * Summarize latency samples without dropping outliers.
 */
pub fn summarize(samples: &[u64]) -> Result<LatencyStatistics, StatisticsError> {
    if samples.is_empty() {
        return Err(StatisticsError::EmptySamples);
    }
    let sample_count =
        u64::try_from(samples.len()).map_err(|_| StatisticsError::SampleCountOverflow(u64::MAX))?;
    let mut sorted = samples.to_vec();
    sorted.sort_unstable();
    let total = samples
        .iter()
        .fold(0u128, |sum, value| sum + u128::from(*value));
    let mean = total as f64 / samples.len() as f64;
    let variance = samples.iter().fold(0.0, |sum, value| {
        let difference = *value as f64 - mean;
        sum + difference * difference
    }) / samples.len() as f64;
    Ok(LatencyStatistics {
        sample_count,
        min_ns: sorted[0],
        mean_ns: mean,
        stddev_ns: variance.sqrt(),
        median_ns: nearest_rank(&sorted, 50.0),
        p90_ns: high_percentile(&sorted, sample_count, 90.0, MIN_SAMPLES_P90),
        p95_ns: high_percentile(&sorted, sample_count, 95.0, MIN_SAMPLES_P95),
        p99_ns: high_percentile(&sorted, sample_count, 99.0, MIN_SAMPLES_P99),
        p999_ns: high_percentile(&sorted, sample_count, 99.9, MIN_SAMPLES_P999),
        max_observed_ns: *sorted.last().expect("nonempty samples"),
    })
}

/**
 * Report whether a percentile is statistically reportable for this sample count.
 */
pub fn percentile_available(percentile: f64, sample_count: u64) -> bool {
    if percentile <= 50.0 {
        return sample_count >= 1;
    }
    if percentile <= 90.0 {
        return sample_count >= MIN_SAMPLES_P90;
    }
    if percentile <= 95.0 {
        return sample_count >= MIN_SAMPLES_P95;
    }
    if percentile <= 99.0 {
        return sample_count >= MIN_SAMPLES_P99;
    }
    sample_count >= MIN_SAMPLES_P999
}

/**
 * Compute a nearest-rank percentile from unsorted samples. Returns `None`
 * when the sample count is insufficient for that percentile.
 */
pub fn percentile(samples: &[u64], percentile: f64) -> Option<u64> {
    let sample_count = u64::try_from(samples.len()).ok()?;
    if !percentile_available(percentile, sample_count) {
        return None;
    }
    let mut sorted = samples.to_vec();
    sorted.sort_unstable();
    Some(nearest_rank(&sorted, percentile))
}

/**
 * Derive overrun counts, percentages, and percentile utilization from a
 * latency summary and a configured execution budget.
 */
pub fn analyze_budget(
    samples: &[u64],
    statistics: &LatencyStatistics,
    limit_ns: u64,
) -> Result<BudgetSummary, StatisticsError> {
    if limit_ns == 0 {
        return Err(StatisticsError::ZeroBudget);
    }
    if samples.is_empty() {
        return Err(StatisticsError::EmptySamples);
    }
    let overrun_count = samples.iter().filter(|value| **value > limit_ns).count() as u64;
    let overrun_ratio = overrun_count as f64 / samples.len() as f64;
    Ok(BudgetSummary {
        limit_ns,
        overrun_count,
        overrun_ratio,
        p50_utilization_percent: utilization(statistics.median_ns, limit_ns),
        p95_utilization_percent: statistics.p95_ns.map(|value| utilization(value, limit_ns)),
        p99_utilization_percent: statistics.p99_ns.map(|value| utilization(value, limit_ns)),
        p999_utilization_percent: statistics.p999_ns.map(|value| utilization(value, limit_ns)),
        max_utilization_percent: utilization(statistics.max_observed_ns, limit_ns),
        p50_remaining_ns: limit_ns.saturating_sub(statistics.median_ns),
        p95_remaining_ns: statistics
            .p95_ns
            .map(|value| limit_ns.saturating_sub(value)),
        p99_remaining_ns: statistics
            .p99_ns
            .map(|value| limit_ns.saturating_sub(value)),
        p999_remaining_ns: statistics
            .p999_ns
            .map(|value| limit_ns.saturating_sub(value)),
        max_remaining_ns: limit_ns.saturating_sub(statistics.max_observed_ns),
    })
}

/**
 * Select one nearest-rank element from an ascending slice.
 */
fn nearest_rank(sorted: &[u64], percentile: f64) -> u64 {
    let count = sorted.len() as f64;
    let rank = (percentile / 100.0 * count).ceil().clamp(1.0, count);
    sorted[rank as usize - 1]
}

/**
 * Report a high percentile only when its minimum sample count is met.
 */
fn high_percentile(
    sorted: &[u64],
    sample_count: u64,
    percentile: f64,
    minimum_samples: u64,
) -> Option<u64> {
    (sample_count >= minimum_samples).then(|| nearest_rank(sorted, percentile))
}

/**
 * Express a latency sample as a percentage of the configured budget.
 */
fn utilization(value_ns: u64, limit_ns: u64) -> f64 {
    value_ns as f64 / limit_ns as f64 * 100.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_empty_input() {
        assert_eq!(summarize(&[]), Err(StatisticsError::EmptySamples));
    }

    #[test]
    fn summarizes_single_sample() {
        let summary = summarize(&[42]).expect("sample");
        assert_eq!(summary.sample_count, 1);
        assert_eq!(summary.median_ns, 42);
        assert_eq!(summary.min_ns, 42);
        assert_eq!(summary.max_observed_ns, 42);
        assert_eq!(summary.p99_ns, None);
    }

    #[test]
    fn known_mean_and_nearest_rank_median() {
        let summary = summarize(&[4, 1, 3, 2]).expect("samples");
        assert!((summary.mean_ns - 2.5).abs() < 1e-12);
        assert_eq!(summary.median_ns, 2);
        assert_eq!(summary.max_observed_ns, 4);
    }

    #[test]
    fn nearest_rank_percentiles() {
        let samples: Vec<u64> = (1..=100).collect();
        let summary = summarize(&samples).expect("samples");
        assert_eq!(summary.p90_ns, Some(90));
        assert_eq!(summary.p95_ns, Some(95));
        assert_eq!(summary.p99_ns, Some(99));
        assert_eq!(summary.p999_ns, None);
        assert_eq!(summary.median_ns, 50);
    }

    #[test]
    fn repeated_values_and_large_integers() {
        let samples = [u64::MAX - 2, u64::MAX - 2, u64::MAX];
        let summary = summarize(&samples).expect("samples");
        assert_eq!(summary.median_ns, u64::MAX - 2);
        assert_eq!(summary.max_observed_ns, u64::MAX);
        assert!(summary.mean_ns.is_finite());
    }

    #[test]
    fn insufficient_high_percentiles() {
        let samples: Vec<u64> = (0..99).collect();
        let summary = summarize(&samples).expect("samples");
        assert!(summary.p90_ns.is_some());
        assert!(summary.p95_ns.is_some());
        assert!(summary.p99_ns.is_none());
        assert!(!percentile_available(99.9, 999));
        assert!(percentile_available(99.9, 1_000));
    }

    #[test]
    fn budget_overruns_exclude_the_exact_limit() {
        let samples = [100, 200, 300];
        let summary = summarize(&samples).expect("samples");
        let budget = analyze_budget(&samples, &summary, 200).expect("budget");
        assert_eq!(budget.overrun_count, 1);
        assert!((budget.overrun_ratio - 1.0 / 3.0).abs() < 1e-12);
        assert!((budget.p50_utilization_percent - 100.0).abs() < 1e-12);
        assert_eq!(budget.p50_remaining_ns, 0);
        assert_eq!(budget.max_remaining_ns, 0);
    }

    #[test]
    fn rejects_zero_budget() {
        let summary = summarize(&[1]).expect("sample");
        assert_eq!(
            analyze_budget(&[1], &summary, 0),
            Err(StatisticsError::ZeroBudget)
        );
    }
}
