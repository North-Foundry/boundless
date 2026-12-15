//! Calibration metadata for monotonic timing measurements.

use std::hint::black_box;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

/// Measured overhead and resolution of the timing infrastructure.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TimerCalibration {
    /// Number of iterations used for each calibration loop, at least one.
    pub iterations: u64,
    /// Mean nanoseconds per clock call in the calibration loop.
    pub now_overhead_ns: f64,
    /// Smallest positive observed clock delta in nanoseconds, or u64::MAX if none was observed.
    pub instant_resolution_ns: u64,
    /// Mean nanoseconds per loop iteration with a black_box call.
    pub black_box_overhead_ns: f64,
}

/// Estimate clock-call overhead, observable resolution, and `black_box` cost.
///
/// These values are metadata. Individual latency samples are never adjusted by
/// subtracting the overhead. A zero iteration count is treated as one.
/// If no positive clock delta is observed, the resolution is reported as
/// u64::MAX nanoseconds.
pub fn calibrate(iterations: u64) -> TimerCalibration {
    let iterations = iterations.max(1);
    let start = Instant::now();
    let mut previous = start;
    let mut minimum_delta = u64::MAX;
    for _ in 0..iterations {
        let current = Instant::now();
        let delta = current.saturating_duration_since(previous);
        if delta > Duration::ZERO {
            minimum_delta = minimum_delta.min(u64::try_from(delta.as_nanos()).unwrap_or(u64::MAX));
        }
        previous = current;
        black_box(current);
    }
    let now_overhead_ns = start.elapsed().as_secs_f64() * 1_000_000_000.0 / iterations as f64;

    let start = Instant::now();
    let mut counter = 0u64;
    for _ in 0..iterations {
        counter = counter.wrapping_add(1);
        black_box(counter);
    }
    let black_box_overhead_ns = start.elapsed().as_secs_f64() * 1_000_000_000.0 / iterations as f64;

    TimerCalibration {
        iterations,
        now_overhead_ns,
        instant_resolution_ns: minimum_delta,
        black_box_overhead_ns,
    }
}
