//! Reusable monotonic timing and sample collection helpers.
//!
//! All timing helpers use `std::time::Instant`, allocate sample storage before
//! measurement begins, and never adjust observations by subtracting timer
//! overhead. Warm-up work runs outside the measured interval.

use std::hint::black_box;
use std::time::{Duration, Instant};

use thiserror::Error;

/// Invalid sampling parameters.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum SamplingError {
    #[error("warm-up operation count {0} is too large for this platform")]
    /// The warm-up count exceeds the platform limit.
    WarmupOverflow(
        /// Rejected warm-up operation count.
        u64,
    ),
    #[error("sample iteration count {0} is too large for this platform")]
    /// The iteration count is zero or exceeds the platform limit.
    IterationOverflow(
        /// Rejected iteration count.
        u64,
    ),
    #[error("warm-up and iteration counts overflow")]
    /// The combined warm-up and iteration count exceeds u64::MAX.
    CountOverflow,
    #[error("measurement repetitions must be positive")]
    /// At least one measurement repetition is required.
    ZeroRepetitions,
    #[error("sample storage for {0} observations is too large for this platform")]
    /// The requested sample count cannot be represented as a platform size.
    StorageOverflow(
        /// Requested number of samples.
        u64,
    ),
    #[error("invalid adaptive sampling plan: {0}")]
    /// Adaptive sample counts, budget or target are inconsistent.
    InvalidAdaptivePlan(
        /// Description of the invalid plan.
        String,
    ),
}

/// Error returned by fallible sampling helpers.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum TrySamplingError<E> {
    #[error(transparent)]
    /// The sampling plan is invalid or its counts exceed a platform limit.
    Sampling(
        /// Invalid sampling plan or count.
        #[from]
        SamplingError,
    ),
    #[error(transparent)]
    /// The measured operation or fixture preparation returned an error.
    Operation(
        /// Error returned by the operation or preparation callback.
        E,
    ),
}

/// Convert a monotonic duration to nanoseconds, saturating only at `u64::MAX`.
pub fn duration_ns(duration: Duration) -> u64 {
    u64::try_from(duration.as_nanos()).unwrap_or(u64::MAX)
}

/// Return nanoseconds elapsed since a monotonic starting point.
pub fn elapsed_ns(start: Instant) -> u64 {
    duration_ns(start.elapsed())
}

/// Validate the shared warm-up, iteration, and repetition inputs.
/// Iterations and repetitions must be positive; counts must fit the platform
/// and the warm-up plus iteration count must fit in u64.
pub fn validate_plan(
    warmup_operations: u64,
    iterations: u64,
    repetitions: u32,
) -> Result<(), SamplingError> {
    if warmup_operations > usize::MAX as u64 {
        return Err(SamplingError::WarmupOverflow(warmup_operations));
    }
    if iterations == 0 || iterations > usize::MAX as u64 {
        return Err(SamplingError::IterationOverflow(iterations));
    }
    if repetitions == 0 {
        return Err(SamplingError::ZeroRepetitions);
    }
    warmup_operations
        .checked_add(iterations)
        .ok_or(SamplingError::CountOverflow)?;
    Ok(())
}

/// Measure one unbatched operation and return its elapsed nanoseconds.
///
/// The result is retained until after the clock stops. Callers must keep setup
/// and correctness verification outside the closure.
pub fn measure_once_ns<T>(operation: impl FnOnce() -> T) -> u64 {
    let start = Instant::now();
    let outcome = operation();
    let elapsed = start.elapsed();
    black_box(&outcome);
    duration_ns(elapsed)
}

/// Sample per-operation average wall time across repetitions.
///
/// For each repetition the configured warm-up runs first, then one monotonic
/// timer spans `iterations` operations. Each returned observation is
/// nanoseconds per operation for that repetition.
pub fn sample_average_ns<F: FnMut()>(
    warmup_operations: u64,
    iterations: u64,
    repetitions: u32,
    mut operation: F,
) -> Result<Vec<f64>, SamplingError> {
    try_sample_average_ns(warmup_operations, iterations, repetitions, || {
        operation();
        Ok::<(), std::convert::Infallible>(())
    })
    .map_err(|error| match error {
        TrySamplingError::Sampling(error) => error,
        TrySamplingError::Operation(never) => match never {},
    })
}

/// Fallible form of [`sample_average_ns`]. The first operation error stops
/// sampling and is returned unchanged.
pub fn try_sample_average_ns<F, E>(
    warmup_operations: u64,
    iterations: u64,
    repetitions: u32,
    mut operation: F,
) -> Result<Vec<f64>, TrySamplingError<E>>
where
    F: FnMut() -> Result<(), E>,
{
    validate_plan(warmup_operations, iterations, repetitions)?;
    let capacity = usize::try_from(repetitions).map_err(|_| {
        TrySamplingError::Sampling(SamplingError::StorageOverflow(u64::from(repetitions)))
    })?;
    let mut samples = Vec::with_capacity(capacity);
    for _ in 0..repetitions {
        for _ in 0..warmup_operations {
            operation().map_err(TrySamplingError::Operation)?;
        }
        let start = Instant::now();
        for _ in 0..iterations {
            operation().map_err(TrySamplingError::Operation)?;
        }
        let elapsed = start.elapsed();
        black_box(&elapsed);
        samples.push(duration_ns(elapsed) as f64 / iterations as f64);
    }
    Ok(samples)
}

/// Collect one individual-operation timing for each measured iteration.
///
/// Warm-up operations are executed once before all measured iterations. The
/// returned vector is preallocated for the requested number of observations.
/// Each value is in nanoseconds. The first operation error stops sampling.
pub fn sample_individual_ns<F, E>(
    warmup_operations: u64,
    iterations: u64,
    mut operation: F,
) -> Result<Vec<f64>, TrySamplingError<E>>
where
    F: FnMut() -> Result<(), E>,
{
    validate_plan(warmup_operations, iterations, 1)?;
    for _ in 0..warmup_operations {
        operation().map_err(TrySamplingError::Operation)?;
    }
    let capacity = usize::try_from(iterations)
        .map_err(|_| TrySamplingError::Sampling(SamplingError::StorageOverflow(iterations)))?;
    let mut samples = Vec::with_capacity(capacity);
    for _ in 0..iterations {
        let start = Instant::now();
        operation().map_err(TrySamplingError::Operation)?;
        let elapsed = start.elapsed();
        black_box(&elapsed);
        samples.push(duration_ns(elapsed) as f64);
    }
    Ok(samples)
}

/// Sample total nanoseconds per operation across repetitions when each iteration
/// has setup that must remain outside the timed interval.
///
/// `prepare` runs once per warm-up or measured iteration before `timed`.
/// The elapsed total for each repetition is divided by the measured operation
/// count, yielding nanoseconds per operation. Fixture destruction is outside
/// the timed interval; the first callback error stops sampling.
pub fn sample_prepared_average_ns<P, F, G, E>(
    warmup_operations: u64,
    iterations: u64,
    repetitions: u32,
    mut prepare: F,
    mut timed: G,
) -> Result<Vec<f64>, TrySamplingError<E>>
where
    F: FnMut() -> Result<P, E>,
    G: FnMut(&mut P) -> Result<(), E>,
{
    validate_plan(warmup_operations, iterations, repetitions)?;
    let capacity = usize::try_from(repetitions).map_err(|_| {
        TrySamplingError::Sampling(SamplingError::StorageOverflow(u64::from(repetitions)))
    })?;
    let mut samples = Vec::with_capacity(capacity);
    for _ in 0..repetitions {
        for _ in 0..warmup_operations {
            let mut fixture = prepare().map_err(TrySamplingError::Operation)?;
            timed(&mut fixture).map_err(TrySamplingError::Operation)?;
        }
        let mut total = Duration::ZERO;
        for _ in 0..iterations {
            let mut fixture = prepare().map_err(TrySamplingError::Operation)?;
            let start = Instant::now();
            timed(&mut fixture).map_err(TrySamplingError::Operation)?;
            total = total.saturating_add(start.elapsed());
        }
        black_box(&total);
        samples.push(duration_ns(total) as f64 / iterations as f64);
    }
    Ok(samples)
}

/// Collect individual timings after per-iteration setup, such as timing an
/// observer poll after its changed transaction has been committed.
/// Preparation and fixture destruction are outside the timed interval. Each
/// value is in nanoseconds; the first callback error stops sampling.
pub fn sample_prepared_individual_ns<P, F, G, E>(
    warmup_operations: u64,
    iterations: u64,
    mut prepare: F,
    mut timed: G,
) -> Result<Vec<f64>, TrySamplingError<E>>
where
    F: FnMut() -> Result<P, E>,
    G: FnMut(&mut P) -> Result<(), E>,
{
    validate_plan(warmup_operations, iterations, 1)?;
    for _ in 0..warmup_operations {
        let mut fixture = prepare().map_err(TrySamplingError::Operation)?;
        timed(&mut fixture).map_err(TrySamplingError::Operation)?;
    }
    let capacity = usize::try_from(iterations)
        .map_err(|_| TrySamplingError::Sampling(SamplingError::StorageOverflow(iterations)))?;
    let mut samples = Vec::with_capacity(capacity);
    for _ in 0..iterations {
        let mut fixture = prepare().map_err(TrySamplingError::Operation)?;
        let start = Instant::now();
        timed(&mut fixture).map_err(TrySamplingError::Operation)?;
        let elapsed = start.elapsed();
        black_box(&elapsed);
        samples.push(duration_ns(elapsed) as f64);
    }
    Ok(samples)
}

/// Measure one throughput batch and return operations and elapsed nanoseconds.
/// The duration is at least one nanosecond to permit rate calculation. A zero
/// count is rejected, and an operation error stops the batch immediately.
pub fn measure_batch<F, E>(
    operations: u64,
    mut operation: F,
) -> Result<(u64, u64), TrySamplingError<E>>
where
    F: FnMut() -> Result<(), E>,
{
    if operations == 0 {
        return Err(TrySamplingError::Sampling(
            SamplingError::IterationOverflow(operations),
        ));
    }
    let start = Instant::now();
    for _ in 0..operations {
        operation().map_err(TrySamplingError::Operation)?;
    }
    let elapsed = start.elapsed();
    black_box(&elapsed);
    Ok((operations, duration_ns(elapsed).max(1)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validates_sampling_inputs() {
        assert!(validate_plan(0, 1, 1).is_ok());
        assert!(matches!(
            validate_plan(0, 0, 1),
            Err(SamplingError::IterationOverflow(0))
        ));
        assert!(matches!(
            validate_plan(0, 1, 0),
            Err(SamplingError::ZeroRepetitions)
        ));
        assert!(matches!(
            validate_plan(u64::MAX, 1, 1),
            Err(SamplingError::CountOverflow)
        ));
    }

    #[test]
    fn sample_counts_match_the_plan_without_measuring_warmup_as_a_sample() {
        let mut operations = 0_u64;
        let samples = sample_average_ns(3, 4, 2, || operations += 1).expect("samples");
        assert_eq!(samples.len(), 2);
        assert_eq!(operations, (3 + 4) * 2);
        assert!(
            samples
                .iter()
                .all(|value| value.is_finite() && *value >= 0.0)
        );
    }

    #[test]
    fn prepared_sampling_excludes_setup_and_returns_requested_sample_count() {
        let mut prepared = 0_u64;
        let mut timed = 0_u64;
        let samples = sample_prepared_average_ns(
            1,
            2,
            3,
            || {
                prepared += 1;
                Ok::<u64, ()>(prepared)
            },
            |fixture| {
                timed += *fixture;
                Ok(())
            },
        )
        .expect("prepared samples");
        assert_eq!(samples.len(), 3);
        assert_eq!(prepared, 9);
        assert!(timed > 0);
    }

    #[test]
    fn propagates_operation_errors_without_emitting_partial_samples() {
        let error = try_sample_average_ns(0, 3, 1, || Err::<(), &'static str>("expected failure"))
            .expect_err("failure");
        assert!(matches!(
            error,
            TrySamplingError::Operation("expected failure")
        ));
    }
}
