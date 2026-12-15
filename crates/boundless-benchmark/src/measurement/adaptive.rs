//! Central adaptive sampling policy for timing observations.
//!
//! Timing workloads start from the configured minimum number of samples. After
//! each additional sample the relative standard error is checked against the
//! configured target. Sampling stops at the target, the maximum sample count or
//! the elapsed-time budget, whichever comes first. Deterministic allocation and
//! memory metrics do not use this sampler.

use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::settings::WorkloadSettings;

use super::sampling::{SamplingError, duration_ns, validate_plan};

/// Why an adaptive sample acquisition completed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AdaptiveStopReason {
    /// The target relative standard error was reached at or after the minimum.
    TargetReached,
    /// The configured maximum number of samples was reached.
    MaxSamples,
    /// The configured sampling time budget was exhausted.
    BudgetExhausted,
}

/// Evidence describing the adaptive sampling actually performed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AdaptiveSamplingRecord {
    /// Minimum samples required before an early stop is considered.
    pub min_samples: u32,
    /// Hard maximum on acquired samples.
    pub max_samples: u32,
    /// Number of samples actually acquired.
    pub samples_taken: u32,
    /// Observed relative standard error of the sample mean, if defined.
    pub relative_standard_error: Option<f64>,
    /// Relative standard error at which sampling may stop.
    pub target_relative_standard_error: f64,
    /// Sampling time budget in nanoseconds.
    pub budget_ns: u64,
    /// Wall time spent sampling, in nanoseconds.
    pub elapsed_ns: u64,
    /// Condition that ended sampling.
    pub stop_reason: AdaptiveStopReason,
}

impl AdaptiveSamplingRecord {
    /// Return whether the acquisition produced at least the configured minimum.
    pub fn reached_minimum(&self) -> bool {
        self.samples_taken >= self.min_samples
    }

    /// Return whether the observed relative standard error met the target.
    pub fn met_target(&self) -> bool {
        self.relative_standard_error
            .is_some_and(|error| error <= self.target_relative_standard_error)
    }
}

/// Samples and the adaptive evidence that produced them.
#[derive(Clone, Debug, PartialEq)]
pub struct AdaptiveSamples {
    /// Acquired observations in acquisition order.
    pub samples: Vec<f64>,
    /// Adaptive acquisition evidence.
    pub record: AdaptiveSamplingRecord,
}

/// Central timing plan derived from the effective request settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SamplingPlan {
    /// Unmeasured operations before each timed sample.
    pub warmup_operations: u64,
    /// Measured operations in each timed sample.
    pub iterations: u64,
    /// Minimum number of samples before an early stop.
    pub min_samples: u32,
    /// Maximum number of samples.
    pub max_samples: u32,
    /// Maximum elapsed time for sample acquisition.
    pub budget: Duration,
    /// Relative standard error target.
    pub relative_sample_error: f64,
}

impl SamplingPlan {
    /// Build the central timing plan from effective request settings.
    pub fn from_settings(settings: &WorkloadSettings) -> Self {
        Self {
            warmup_operations: settings.warmup_operations,
            iterations: settings.iterations,
            min_samples: settings.repetitions,
            max_samples: settings.max_samples,
            budget: Duration::from_nanos(settings.sampling_budget_ns),
            relative_sample_error: settings.relative_sample_error,
        }
    }

    /// Derive a workload-specific plan while preserving the centralized
    /// adaptive limits. Scales keep expensive or very cheap workloads inside
    /// the same configured sample plan; the actual counts are recorded in each
    /// metric's comparability parameters.
    pub fn scaled(&self, numerator: u64, denominator: u64) -> Self {
        debug_assert!(denominator > 0);
        let denominator = denominator.max(1);
        Self {
            warmup_operations: scale_count(self.warmup_operations, numerator, denominator),
            iterations: scale_count(self.iterations, numerator, denominator),
            ..*self
        }
    }
}

fn scale_count(value: u64, numerator: u64, denominator: u64) -> u64 {
    value
        .saturating_mul(numerator)
        .checked_div(denominator)
        .unwrap_or(value)
        .max(1)
}

/// Relative standard error of the sample mean: `stddev / (sqrt(n) * |mean|)`.
/// A zero mean with nonzero spread reports infinity; a zero-variance sample
/// reports zero.
pub fn relative_standard_error(samples: &[f64]) -> Option<f64> {
    if samples.len() < 2 || samples.iter().any(|sample| !sample.is_finite()) {
        return None;
    }
    let count = samples.len() as f64;
    let mean = samples.iter().sum::<f64>() / count;
    let variance = samples
        .iter()
        .map(|sample| {
            let difference = sample - mean;
            difference * difference
        })
        .sum::<f64>()
        / count;
    let standard_error = variance.sqrt() / count.sqrt();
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

/// Acquire per-operation average timings until the adaptive plan stops.
pub fn sample_adaptive_average_ns<F: FnMut()>(
    plan: &SamplingPlan,
    mut operation: F,
) -> Result<AdaptiveSamples, SamplingError> {
    validate_adaptive_plan(plan)?;
    adaptive_samples(plan, || {
        for _ in 0..plan.warmup_operations {
            operation();
        }
        let start = Instant::now();
        for _ in 0..plan.iterations {
            operation();
        }
        duration_ns(start.elapsed())
    })
}

/// Acquire per-operation average timings while allowing fixture preparation
/// outside the timed interval. `prepare` and `timed` run once per planned
/// operation, matching [`super::sampling::sample_prepared_average_ns`].
pub fn sample_adaptive_prepared_ns<P, F, G>(
    plan: &SamplingPlan,
    mut prepare: F,
    mut timed: G,
) -> Result<AdaptiveSamples, SamplingError>
where
    F: FnMut() -> P,
    G: FnMut(&mut P),
{
    validate_adaptive_plan(plan)?;
    adaptive_samples(plan, || {
        for _ in 0..plan.warmup_operations {
            let mut fixture = prepare();
            timed(&mut fixture);
        }
        let mut total = Duration::ZERO;
        for _ in 0..plan.iterations {
            let mut fixture = prepare();
            let start = Instant::now();
            timed(&mut fixture);
            total = total.saturating_add(start.elapsed());
        }
        duration_ns(total)
    })
}

fn adaptive_samples<H>(
    plan: &SamplingPlan,
    mut measured_sample_ns: H,
) -> Result<AdaptiveSamples, SamplingError>
where
    H: FnMut() -> u64,
{
    let capacity = usize::try_from(plan.max_samples)
        .map_err(|_| SamplingError::StorageOverflow(u64::from(plan.max_samples)))?;
    let started = Instant::now();
    let mut samples = Vec::with_capacity(capacity);
    let stop_reason = loop {
        let elapsed_ns = measured_sample_ns();
        samples.push(elapsed_ns as f64 / plan.iterations as f64);

        let count = u32::try_from(samples.len()).unwrap_or(u32::MAX);
        let error = relative_standard_error(&samples);
        if count >= plan.max_samples {
            break AdaptiveStopReason::MaxSamples;
        }
        if count >= plan.min_samples
            && error.is_some_and(|error| error <= plan.relative_sample_error)
        {
            break AdaptiveStopReason::TargetReached;
        }
        if started.elapsed() >= plan.budget {
            break AdaptiveStopReason::BudgetExhausted;
        }
    };
    let samples_taken = u32::try_from(samples.len()).unwrap_or(u32::MAX);
    let observed_error = relative_standard_error(&samples);
    Ok(AdaptiveSamples {
        samples,
        record: AdaptiveSamplingRecord {
            min_samples: plan.min_samples,
            max_samples: plan.max_samples,
            samples_taken,
            relative_standard_error: observed_error,
            target_relative_standard_error: plan.relative_sample_error,
            budget_ns: duration_ns(plan.budget),
            elapsed_ns: duration_ns(started.elapsed()),
            stop_reason,
        },
    })
}

fn validate_adaptive_plan(plan: &SamplingPlan) -> Result<(), SamplingError> {
    validate_plan(plan.warmup_operations, plan.iterations, plan.min_samples)?;
    if plan.max_samples < plan.min_samples {
        return Err(SamplingError::InvalidAdaptivePlan(
            "max_samples must not be smaller than min_samples".to_owned(),
        ));
    }
    if plan.budget.is_zero() {
        return Err(SamplingError::InvalidAdaptivePlan(
            "sampling budget must be positive".to_owned(),
        ));
    }
    if !plan.relative_sample_error.is_finite()
        || plan.relative_sample_error <= 0.0
        || plan.relative_sample_error >= 1.0
    {
        return Err(SamplingError::InvalidAdaptivePlan(
            "relative sample error must be in (0, 1)".to_owned(),
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plan(min_samples: u32, max_samples: u32) -> SamplingPlan {
        SamplingPlan {
            warmup_operations: 2,
            iterations: 3,
            min_samples,
            max_samples,
            budget: Duration::from_secs(60),
            relative_sample_error: 0.05,
        }
    }

    #[test]
    fn adaptive_loop_stops_at_target_max_and_budget_boundaries() {
        let target_plan = plan(3, 5);
        let mut calls = 0_u32;
        let samples = adaptive_samples(&target_plan, || {
            calls += 1;
            100
        })
        .expect("samples");
        assert_eq!(calls, 3);
        assert_eq!(
            samples.record.stop_reason,
            AdaptiveStopReason::TargetReached
        );
        assert_eq!(samples.record.samples_taken, 3);

        let max_plan = plan(2, 4);
        let mut calls = 0_u64;
        let samples = adaptive_samples(&max_plan, || {
            calls += 1;
            calls * 100
        })
        .expect("samples");
        assert_eq!(calls, 4);
        assert_eq!(samples.record.stop_reason, AdaptiveStopReason::MaxSamples);

        let mut budget_plan = plan(3, 9);
        budget_plan.budget = Duration::from_nanos(1);
        let samples = adaptive_samples(&budget_plan, || 100).expect("samples");
        assert_eq!(
            samples.record.stop_reason,
            AdaptiveStopReason::BudgetExhausted
        );
        assert_eq!(samples.record.samples_taken, 1);
        assert!(!samples.record.reached_minimum());
    }

    #[test]
    fn sampling_plan_and_scaling_drive_actual_operation_counts() {
        let mut settings = crate::settings::WorkloadSettings {
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 1_000_000,
            warmup_operations: 2,
            iterations: 3,
            repetitions: 2,
            batch_size: 1,
            seed: 1,
            max_workload_duration_ns: 60_000_000_000,
            max_samples: 3,
            sampling_budget_ns: 60_000_000_000,
            relative_sample_error: 0.05,
        };
        let base = SamplingPlan::from_settings(&settings);
        let mut operations = 0_u64;
        let samples = sample_adaptive_average_ns(&base, || operations += 1).expect("samples");
        assert!((2..=3).contains(&samples.samples.len()));
        assert_eq!(operations, (2 + 3) * samples.samples.len() as u64);
        let base_per_sample = operations / samples.samples.len() as u64;

        settings.iterations = 7;
        settings.warmup_operations = 5;
        let changed = SamplingPlan::from_settings(&settings);
        let mut changed_operations = 0_u64;
        let samples =
            sample_adaptive_average_ns(&changed, || changed_operations += 1).expect("samples");
        assert!((2..=3).contains(&samples.samples.len()));
        assert_eq!(changed_operations, (5 + 7) * samples.samples.len() as u64);
        let changed_per_sample = changed_operations / samples.samples.len() as u64;
        assert_eq!(base_per_sample, 5);
        assert_eq!(changed_per_sample, 12);
        assert_ne!(base_per_sample, changed_per_sample);

        let scaled = base.scaled(10, 2);
        assert_eq!(scaled.iterations, 15);
        assert_eq!(scaled.warmup_operations, 10);
    }

    #[test]
    fn rejects_inconsistent_adaptive_plan() {
        let mut invalid = plan(4, 3);
        assert!(validate_adaptive_plan(&invalid).is_err());
        invalid = plan(1, 2);
        invalid.relative_sample_error = 0.0;
        assert!(validate_adaptive_plan(&invalid).is_err());
    }
}
