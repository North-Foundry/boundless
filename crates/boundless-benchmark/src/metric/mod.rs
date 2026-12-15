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

pub use comparison::{MetricComparison, MetricStatus, compare_metric_values};
pub use definition::{
    METRIC_SCHEMA_VERSION, MetricAggregation, MetricComparability, MetricDefinition,
    MetricDirection, MetricMode, MetricTolerance, MetricUnit,
};
pub use summary::{MetricError, MetricSummary, MetricValue, percentile_available};
