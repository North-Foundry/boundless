//! Standardized, reproducible, and Git-aware benchmark infrastructure for
//! Boundless.
//!
//! `boundless-benchmark` centralizes the measurement methodology while each
//! benchmarked crate owns its workload implementation and history under
//! `benches/performance/<name>/`. Production crates never depend on this
//! development tool.
//!
//! # Architecture
//!
//! - [`measurement`] provides monotonic timing, sampling, allocation counting,
//!   live/peak memory tracking and timer calibration.
//! - [`metric`] defines units, directions, tolerances, comparable summaries and
//!   noise-aware classifications.
//! - [`blb`] parses and discovers declarative benchmark definitions.
//! - [`external`] is the versioned protocol implemented by crate-owned benchmark
//!   executables.
//! - [`external_runner`] prepares detached Git worktrees, builds and runs
//!   historical revisions, and captures explicit success or failure outcomes.
//! - [`report`], [`history`] and [`replay`] generate and persist structured
//!   Markdown/JSON reports, discover official baselines, and reproduce saved
//!   measurements.
//!
//! # Example
//!
//! Benchmark implementations use the shared metric types to return stable,
//! comparable observations:
//!
//! ```
//! use boundless_benchmark::metric::{
//!     MetricAggregation, MetricComparability, MetricDefinition, MetricDirection,
//!     MetricMode, MetricSummary, MetricTolerance, MetricUnit, MetricValue,
//! };
//! use boundless_benchmark::external::MEASUREMENT_METHODOLOGY_VERSION;
//!
//! let definition = MetricDefinition::new(
//!     "operation_latency",
//!     "Operation latency",
//!     MetricUnit::Nanoseconds,
//!     MetricDirection::LowerIsBetter,
//!     MetricTolerance::noisy(0.10),
//!     MetricComparability::new(
//!         "example:benchmark",
//!         1,
//!         1,
//!         MEASUREMENT_METHODOLOGY_VERSION,
//!         MetricMode::Latency,
//!         MetricAggregation::Median,
//!     ),
//! )?;
//! let summary = MetricSummary::from_samples(&[10.0, 11.0, 12.0], MetricAggregation::Median)?;
//! let value = MetricValue::new(definition, summary)?;
//! assert_eq!(value.summary.value, 11.0);
//! # Ok::<(), boundless_benchmark::metric::MetricError>(())
//! ```
#![deny(unsafe_op_in_unsafe_fn)]
#![warn(missing_docs)]

pub mod blb;
pub mod blb_cli;
pub mod cli;
pub mod config;
pub mod environment;
pub mod external;
pub mod external_runner;
pub mod git;
pub mod history;
pub mod measurement;
pub mod metadata;
pub mod metric;
pub mod replay;
pub mod report;
pub mod revision;
pub mod settings;
pub mod worktree;

pub use config::{BenchmarkConfig, PolicyMode, Profile};
pub use report::BenchmarkReport;
pub use settings::{BenchmarkParameters, ParameterValue, WorkloadSettings};
