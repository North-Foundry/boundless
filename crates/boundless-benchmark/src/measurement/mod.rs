//! Timing and allocation measurement primitives.

/// Adaptive sampling policy for timing observations.
pub mod adaptive;
/// Thread local allocation accounting and tracked intervals.
pub mod allocations;
/// Clock and optimization barrier calibration.
pub mod calibration;
/// Monotonic timing and sampling helpers.
pub mod sampling;

pub use adaptive::{
    AdaptiveSamples, AdaptiveSamplingRecord, AdaptiveStopReason, SamplingPlan,
    relative_standard_error, sample_adaptive_average_ns, sample_adaptive_prepared_ns,
};
pub use calibration::{TimerCalibration, calibrate};
pub use sampling::{
    SamplingError, TrySamplingError, duration_ns, elapsed_ns, measure_batch, measure_once_ns,
    sample_average_ns, sample_individual_ns, sample_prepared_average_ns,
    sample_prepared_individual_ns, try_sample_average_ns, validate_plan,
};
