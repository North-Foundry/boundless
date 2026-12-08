//! Shared deterministic fixture construction for built-in workloads.

use boundless_sdk::{AxisSpace, Scalar};

use crate::registry::{BenchmarkError, BenchmarkParameters, WorkloadSettings};

/**
 * Construct a dynamically named axis space with linear, rotary, or mixed units.
 */
pub fn axis_space(count: usize, unit: &str) -> Result<AxisSpace, BenchmarkError> {
    if count == 0 || count > 64 {
        return Err(BenchmarkError::new("axis_count must be between 1 and 64"));
    }
    let mut builder = AxisSpace::builder();
    for index in 0..count {
        let name = axis_name(index);
        builder = match unit {
            "linear" => builder.linear(name),
            "rotary" => builder.rotary(name),
            "mixed" if index % 2 == 0 => builder.linear(name),
            "mixed" => builder.rotary(name),
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported axis unit {other:?}"
                )));
            }
        };
    }
    builder
        .build()
        .map_err(|error| BenchmarkError::new(error.to_string()))
}

/**
 * Return a distinct, non-palindromic axis name for each index.
 */
pub fn axis_name(index: usize) -> String {
    const PREFIXES: [&str; 6] = ["X", "Y", "Z", "A", "B", "C"];
    if let Some(name) = PREFIXES.get(index) {
        (*name).to_owned()
    } else {
        format!("U{}", index + 1)
    }
}

/**
 * Return nontrivial positive and negative coordinates for a fixture.
 */
pub fn coordinates(count: usize, offset: Scalar) -> Vec<Scalar> {
    (0..count)
        .map(|index| {
            let magnitude = (index as Scalar + 1.0) * 10.0;
            let sign = if index % 2 == 0 { 1.0 } else { -1.0 };
            offset + sign * magnitude
        })
        .collect()
}

/**
 * Return a target vector displaced from the start on every axis.
 */
pub fn target_coordinates(start: &[Scalar]) -> Vec<Scalar> {
    start
        .iter()
        .enumerate()
        .map(|(index, coordinate)| coordinate + (index as Scalar + 1.0) * 5.0)
        .collect()
}

/**
 * Read and validate a required axis count.
 */
pub fn axis_count(parameters: &BenchmarkParameters) -> Result<usize, BenchmarkError> {
    let count = parameters
        .integer("axis_count")
        .ok_or_else(|| BenchmarkError::new("missing integer parameter axis_count"))?;
    usize::try_from(count)
        .ok()
        .filter(|count| (1..=64).contains(count))
        .ok_or_else(|| BenchmarkError::new("axis_count must be between 1 and 64"))
}

/**
 * Read a text parameter, defaulting when absent.
 */
pub fn text<'a>(parameters: &'a BenchmarkParameters, name: &str, default: &'a str) -> &'a str {
    parameters.text(name).unwrap_or(default)
}

/**
 * Reject a logical duration that would exceed the configured bound.
 */
pub fn validate_logical_duration(
    settings: &WorkloadSettings,
    planned_operations: u64,
) -> Result<(), BenchmarkError> {
    let required = settings
        .logical_tick_ns
        .checked_mul(planned_operations.max(1))
        .ok_or_else(|| BenchmarkError::new("logical duration overflowed"))?;
    if required > settings.max_workload_duration_ns {
        return Err(BenchmarkError::new(format!(
            "workload requires {required} ns of logical time, above the configured {} ns bound",
            settings.max_workload_duration_ns
        )));
    }
    Ok(())
}
