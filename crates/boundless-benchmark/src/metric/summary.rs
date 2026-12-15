use serde::{Deserialize, Serialize};
use thiserror::Error;

use super::definition::{MetricAggregation, MetricDefinition};
use crate::measurement::AdaptiveSamplingRecord;

/// Statistical summary computed from one or more finite observations.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MetricSummary {
    /// Canonical aggregate used for comparison (chosen by the definition).
    pub value: f64,
    /// Number of raw observations summarized.
    pub sample_count: u64,
    /// Smallest observation in the metric unit.
    pub minimum: f64,
    /// Largest observation in the metric unit.
    pub maximum: f64,
    /// Arithmetic mean in the metric unit.
    pub mean: f64,
    /// Population standard deviation in the metric unit.
    pub stddev: f64,
    /// Nearest rank median in the metric unit.
    pub median: f64,
    /// Nearest rank 90th percentile, available with at least 10 samples.
    pub p90: Option<f64>,
    /// Nearest rank 95th percentile, available with at least 20 samples.
    pub p95: Option<f64>,
    /// Nearest rank 99th percentile, available with at least 100 samples.
    pub p99: Option<f64>,
    /// Nearest rank 99.9th percentile, available with at least 1000 samples.
    pub p999: Option<f64>,
}

impl MetricSummary {
    /// Summarize finite raw observations with the requested aggregation.
    pub fn from_samples(
        samples: &[f64],
        aggregation: MetricAggregation,
    ) -> Result<Self, MetricError> {
        if samples.is_empty() {
            return Err(MetricError::EmptySamples);
        }
        if samples.iter().any(|sample| !sample.is_finite()) {
            return Err(MetricError::NonFiniteObservation);
        }
        if aggregation == MetricAggregation::Single && samples.len() != 1 {
            return Err(MetricError::SingleSampleRequired(samples.len()));
        }
        let mut sorted = samples.to_vec();
        sorted.sort_by(f64::total_cmp);
        let sample_count =
            u64::try_from(samples.len()).map_err(|_| MetricError::TooManySamples(samples.len()))?;
        let mean = samples.iter().sum::<f64>() / samples.len() as f64;
        let variance = samples
            .iter()
            .map(|sample| {
                let difference = sample - mean;
                difference * difference
            })
            .sum::<f64>()
            / samples.len() as f64;
        let median = nearest_rank(&sorted, 50.0);
        let value = match aggregation {
            MetricAggregation::Single | MetricAggregation::Median => median,
            MetricAggregation::Mean => mean,
            MetricAggregation::Minimum => sorted[0],
            MetricAggregation::Maximum => *sorted.last().expect("nonempty samples"),
            MetricAggregation::Sum => sorted.iter().sum(),
        };
        Ok(Self {
            value,
            sample_count,
            minimum: sorted[0],
            maximum: *sorted.last().expect("nonempty samples"),
            mean,
            stddev: variance.sqrt(),
            median,
            p90: gated_percentile(&sorted, sample_count, 90.0, 10),
            p95: gated_percentile(&sorted, sample_count, 95.0, 20),
            p99: gated_percentile(&sorted, sample_count, 99.0, 100),
            p999: gated_percentile(&sorted, sample_count, 99.9, 1_000),
        })
    }

    /// Summarize a single deterministic observation.
    pub fn from_value(value: f64) -> Result<Self, MetricError> {
        if !value.is_finite() {
            return Err(MetricError::NonFiniteObservation);
        }
        Self::from_samples(&[value], MetricAggregation::Single)
    }

    /// Return the standard error of the mean for sample-based observations.
    /// A single observation or zero variance has zero estimated standard error.
    pub fn standard_error(&self) -> f64 {
        if self.sample_count < 2 {
            0.0
        } else {
            self.stddev / (self.sample_count as f64).sqrt()
        }
    }

    /// Validate finite values, ordering, and sample-size percentile availability.
    pub fn validate(&self) -> Result<(), MetricError> {
        if self.sample_count == 0 {
            return Err(MetricError::EmptySamples);
        }
        for value in [
            Some(self.value),
            Some(self.minimum),
            Some(self.maximum),
            Some(self.mean),
            Some(self.stddev),
            Some(self.median),
            self.p90,
            self.p95,
            self.p99,
            self.p999,
        ]
        .into_iter()
        .flatten()
        {
            if !value.is_finite() {
                return Err(MetricError::NonFiniteObservation);
            }
        }
        if self.minimum > self.maximum
            || self.median < self.minimum
            || self.median > self.maximum
            || self.mean < self.minimum
            || self.mean > self.maximum
            || self.stddev < 0.0
        {
            return Err(MetricError::InconsistentSummary);
        }
        let mut previous = self.median;
        for (value, percentile, minimum_samples) in [
            (self.p90, 90.0, 10),
            (self.p95, 95.0, 20),
            (self.p99, 99.0, 100),
            (self.p999, 99.9, 1_000),
        ] {
            if let Some(value) = value {
                if value < previous || value > self.maximum {
                    return Err(MetricError::InconsistentSummary);
                }
                if !percentile_available(percentile, self.sample_count)
                    || self.sample_count < minimum_samples
                {
                    return Err(MetricError::UnavailablePercentile(percentile));
                }
                previous = value;
            }
        }
        Ok(())
    }
}

/// Return whether a percentile has enough observations to be reported.
pub fn percentile_available(percentile: f64, sample_count: u64) -> bool {
    if percentile <= 50.0 {
        return sample_count >= 1;
    }
    if percentile <= 90.0 {
        return sample_count >= 10;
    }
    if percentile <= 95.0 {
        return sample_count >= 20;
    }
    if percentile <= 99.0 {
        return sample_count >= 100;
    }
    sample_count >= 1_000
}

/// One metric definition paired with its observed summary.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MetricValue {
    /// Declaration of the metric and its comparison rules.
    pub definition: MetricDefinition,
    /// Statistics of the observed values in the declared unit.
    pub summary: MetricSummary,
    /// Adaptive sampling evidence for timing metrics, when collected.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sampling: Option<AdaptiveSamplingRecord>,
    /// Raw per-repetition observations used to build the summary. Kept for
    /// exact merging of order-balanced comparison passes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub observations: Option<Vec<f64>>,
}

impl MetricValue {
    /// Construct and validate a metric observation.
    pub fn new(definition: MetricDefinition, summary: MetricSummary) -> Result<Self, MetricError> {
        let value = Self {
            definition,
            summary,
            sampling: None,
            observations: None,
        };
        value.validate()?;
        Ok(value)
    }

    /// Build an observation from raw samples using definition aggregation.
    pub fn from_samples(
        definition: MetricDefinition,
        samples: &[f64],
    ) -> Result<Self, MetricError> {
        let summary = MetricSummary::from_samples(samples, definition.comparability.aggregation)?;
        Ok(Self::new(definition, summary)?.with_observations(samples.to_vec()))
    }

    /// Build a deterministic single-value observation.
    pub fn from_value(definition: MetricDefinition, value: f64) -> Result<Self, MetricError> {
        let summary = MetricSummary::from_value(value)?;
        Ok(Self::new(definition, summary)?.with_observations(vec![value]))
    }

    /// Attach raw observations that produced the summary.
    pub fn with_observations(mut self, observations: Vec<f64>) -> Self {
        self.observations = Some(observations);
        self
    }

    /// Attach evidence describing how timing observations were acquired.
    pub fn with_sampling(mut self, sampling: AdaptiveSamplingRecord) -> Self {
        self.sampling = Some(sampling);
        self
    }

    /// Validate definition and summary.
    pub fn validate(&self) -> Result<(), MetricError> {
        self.definition.validate()?;
        self.summary.validate()?;
        if let Some(sampling) = &self.sampling {
            if u64::from(sampling.samples_taken) != self.summary.sample_count {
                return Err(MetricError::InvalidSamplingEvidence(
                    "adaptive sample count differs from the summary sample count".to_owned(),
                ));
            }
            if sampling.min_samples == 0
                || sampling.max_samples < sampling.min_samples
                || sampling.samples_taken == 0
                || sampling.samples_taken > sampling.max_samples
            {
                return Err(MetricError::InvalidSamplingEvidence(
                    "adaptive sample counts are inconsistent".to_owned(),
                ));
            }
        }
        if let Some(observations) = &self.observations
            && (observations.is_empty()
                || observations.len() as u64 != self.summary.sample_count
                || observations.iter().any(|value| !value.is_finite()))
        {
            return Err(MetricError::InvalidObservations);
        }
        Ok(())
    }

    /// Return the relative standard error of the sample mean, if defined.
    pub fn relative_standard_error(&self) -> Option<f64> {
        if self.summary.sample_count < 2 {
            return None;
        }
        let mean = self.summary.mean;
        let standard_error = self.summary.standard_error();
        if mean == 0.0 {
            Some(if standard_error == 0.0 {
                0.0
            } else {
                f64::INFINITY
            })
        } else {
            Some(standard_error / mean.abs())
        }
    }
}

fn nearest_rank(sorted: &[f64], percentile: f64) -> f64 {
    let count = sorted.len() as f64;
    let rank = (percentile / 100.0 * count).ceil().clamp(1.0, count);
    sorted[rank as usize - 1]
}

fn gated_percentile(
    sorted: &[f64],
    sample_count: u64,
    percentile: f64,
    minimum_samples: u64,
) -> Option<f64> {
    (sample_count >= minimum_samples).then(|| nearest_rank(sorted, percentile))
}

/// Rejected metric declaration, observation, or comparison.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum MetricError {
    /// The identifier does not meet the metric naming rules.
    #[error("invalid metric identifier: {0:?}")]
    InvalidMetricId(String),
    /// The metric name is empty.
    #[error("metric {0} has an empty name")]
    InvalidMetricName(String),
    /// A custom unit symbol is invalid.
    #[error("invalid metric unit: {0}")]
    InvalidUnit(String),
    #[error(
        "invalid tolerance relative={relative} absolute={absolute} confidence={confidence_multiplier}"
    )]
    /// A tolerance or confidence multiplier is negative or nonfinite.
    InvalidTolerance {
        /// Relative tolerance as a fraction.
        relative: f64,
        /// Absolute tolerance in the metric unit.
        absolute: f64,
        /// Multiplier applied to the combined standard error.
        confidence_multiplier: f64,
    },
    /// Required workload identity or version metadata is missing.
    #[error("metric {0} has incomplete comparability metadata")]
    InvalidComparability(String),
    /// No observations were provided.
    #[error("metric observations must not be empty")]
    EmptySamples,
    /// An observation or statistic is not finite.
    #[error("metric observations must be finite")]
    NonFiniteObservation,
    /// Single aggregation received a count other than one.
    #[error("single aggregation requires exactly one sample, got {0}")]
    SingleSampleRequired(usize),
    /// The sample count cannot be represented.
    #[error("sample count {0} is too large for this platform")]
    TooManySamples(usize),
    /// Summary statistics violate ordering or range constraints.
    #[error("metric summary statistics are inconsistent")]
    InconsistentSummary,
    /// The sample count is too small for the requested percentile.
    #[error("P{0} requires more observations than were supplied")]
    UnavailablePercentile(f64),
    /// Adaptive sampling evidence is inconsistent with the summarized samples.
    #[error("invalid sampling evidence: {0}")]
    InvalidSamplingEvidence(
        /// Description of the inconsistency.
        String,
    ),
    /// Raw observations are missing, nonfinite, or inconsistent with the summary.
    #[error("metric observations are inconsistent with the summary sample count")]
    InvalidObservations,
}
