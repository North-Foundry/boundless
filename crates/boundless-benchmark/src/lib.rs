//! Standalone benchmark definition, measurement, persistence, and comparison
//! infrastructure for Boundless.
//!
//! The crate is a development tool. Production crates never depend on it, and
//! it consumes motion behavior only through the public SDK contracts plus the
//! standard implementations.
#![deny(unsafe_op_in_unsafe_fn)]

pub mod build;
pub mod cli;
pub mod comparison;
pub mod config;
pub mod definition;
pub mod discovery;
pub mod environment;
pub mod git;
pub mod measurement;
pub mod orchestrator;
pub mod protocol;
pub mod registry;
pub mod reporting;
pub mod results;
pub mod revision;
pub mod statistics;
pub mod storage;
pub mod worker;
pub mod workloads;

pub use config::{BenchmarkConfig, MeasurementMode, Profile, RegressionPolicy};
pub use registry::{
    BenchmarkParameters, BenchmarkRegistry, BenchmarkWorkload, ParameterValue, PreparedWorkload,
    WorkloadDescriptor, WorkloadDetails, WorkloadSettings,
};
pub use results::{BenchmarkResult, BenchmarkRun, CheckpointStatus, ResultStatus, SCHEMA_VERSION};

#[global_allocator]
static GLOBAL: measurement::allocations::CountingAllocator =
    measurement::allocations::CountingAllocator;
