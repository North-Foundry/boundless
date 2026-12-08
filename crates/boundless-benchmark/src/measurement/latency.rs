use std::hint::black_box;
use std::time::Instant;

use crate::registry::{BenchmarkError, PreparedWorkload};

/**
 * Measure individual operations using a monotonic clock.
 *
 * Sample storage is allocated before measurement begins. The elapsed duration
 * is captured immediately after the operation returns and before any result
 * inspection. No logging or assertions occur inside the timed interval.
 */
pub fn measure_latency(
    workload: &mut dyn PreparedWorkload,
    iterations: u64,
) -> Result<Vec<u64>, BenchmarkError> {
    let capacity = usize::try_from(iterations)
        .map_err(|_| BenchmarkError::new("iteration count is not representable"))?;
    let mut samples = Vec::with_capacity(capacity);
    for _ in 0..iterations {
        let start = Instant::now();
        let outcome = workload.operation();
        let elapsed = start.elapsed();
        black_box(&outcome);
        outcome?;
        samples.push(nanoseconds(elapsed));
    }
    Ok(samples)
}

/**
 * Convert a duration to whole nanoseconds, saturating only at the u64 limit.
 */
fn nanoseconds(duration: std::time::Duration) -> u64 {
    u64::try_from(duration.as_nanos()).unwrap_or(u64::MAX)
}
