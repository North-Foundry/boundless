use std::hint::black_box;
use std::time::Instant;

use serde::{Deserialize, Serialize};

use crate::registry::{BenchmarkError, PreparedWorkload};

/// Batch throughput observation for one repetition.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThroughputMeasurement {
    pub operations: u64,
    pub duration_ns: u64,
}

impl ThroughputMeasurement {
    /**
     * Return completed operations per wall-clock second.
     */
    pub fn operations_per_second(&self) -> f64 {
        self.operations as f64 * 1_000_000_000.0 / self.duration_ns.max(1) as f64
    }

    /**
     * Return average wall-clock nanoseconds per operation.
     */
    pub fn mean_nanoseconds_per_operation(&self) -> f64 {
        self.duration_ns as f64 / self.operations as f64
    }
}

/**
 * Time whole batches so the relative cost of clock reads stays small.
 *
 * The reported duration is the sum of measured batches. It is clamped to one
 * nanosecond if the monotonic clock cannot resolve a positive interval; this
 * floor is reported rather than an infinite rate.
 */
pub fn measure_throughput(
    workload: &mut dyn PreparedWorkload,
    iterations: u64,
    batch_size: u64,
) -> Result<ThroughputMeasurement, BenchmarkError> {
    if batch_size == 0 {
        return Err(BenchmarkError::new("batch size must be positive"));
    }
    let mut operations = 0u64;
    let mut duration_ns = 0u64;
    while operations < iterations {
        let count = batch_size.min(iterations - operations);
        let start = Instant::now();
        for _ in 0..count {
            workload.operation()?;
        }
        let elapsed = start.elapsed();
        black_box(elapsed);
        duration_ns =
            duration_ns.saturating_add(u64::try_from(elapsed.as_nanos()).unwrap_or(u64::MAX));
        operations += count;
    }
    Ok(ThroughputMeasurement {
        operations,
        duration_ns: duration_ns.max(1),
    })
}
