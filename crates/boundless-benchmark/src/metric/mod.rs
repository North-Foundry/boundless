//! Generic metric definitions, observations, tolerances, and classification.
//!
//! The reporting layer uses these contracts without knowing which workload
//! produced a metric. Timing and allocation primitives populate summaries;
//! comparisons use the declared unit, direction, tolerance, and comparability
//! metadata rather than hardcoded metric names.

mod comparison;
mod definition;
mod summary;

#[cfg(test)]
mod tests;

pub use comparison::{
    MAX_TIMING_RELATIVE_STANDARD_ERROR, MIN_TIMING_SAMPLES, MetricComparison, MetricStatus,
    compare_metric_values,
};
pub use definition::{
    DEFAULT_TIMING_RELATIVE_TOLERANCE, METRIC_SCHEMA_VERSION, MetricAggregation,
    MetricComparability, MetricDefinition, MetricDirection, MetricMode, MetricReliability,
    MetricTolerance, MetricUnit,
};
pub use summary::{MetricError, MetricSummary, MetricValue, percentile_available};
