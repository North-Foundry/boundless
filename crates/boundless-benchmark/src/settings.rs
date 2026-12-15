//! Typed benchmark parameters and effective measurement settings.

use std::collections::BTreeMap;
use std::time::Duration;

use serde::de::{self, Visitor};
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use thiserror::Error;

/// A typed, JSON-stable benchmark parameter value.
#[derive(Clone, Debug, PartialEq)]
pub enum ParameterValue {
    /// Signed 64-bit integer parameter, serialized as a JSON number.
    Integer(i64),
    /// Floating point parameter; only finite values can be serialized.
    Float(f64),
    /// Boolean parameter, serialized as a JSON boolean.
    Bool(bool),
    /// Owned text parameter, serialized as a JSON string.
    Text(String),
}

impl ParameterValue {
    /// Return the type label used in parameter diagnostics.
    pub fn kind(&self) -> &'static str {
        match self {
            Self::Integer(_) => "integer",
            Self::Float(_) => "float",
            Self::Bool(_) => "boolean",
            Self::Text(_) => "text",
        }
    }

    /// Copy the integer value, or return None for other types.
    pub fn as_integer(&self) -> Option<i64> {
        match self {
            Self::Integer(value) => Some(*value),
            _ => None,
        }
    }

    /// Return the floating point value without converting integers or other types.
    pub fn as_float(&self) -> Option<f64> {
        match self {
            Self::Float(value) => Some(*value),
            _ => None,
        }
    }

    /// Return the boolean value, or None if this parameter has another type.
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(value) => Some(*value),
            _ => None,
        }
    }

    /// Borrow the text value, or return None for nontext parameters.
    pub fn as_text(&self) -> Option<&str> {
        match self {
            Self::Text(value) => Some(value.as_str()),
            _ => None,
        }
    }

    /// Reject nonfinite floating point values, which cannot be represented in JSON.
    pub fn validate(&self) -> Result<(), SettingsError> {
        if let Self::Float(value) = self
            && !value.is_finite()
        {
            return Err(SettingsError::NonFiniteParameter(*value));
        }
        Ok(())
    }
}

impl Serialize for ParameterValue {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        match self {
            Self::Integer(value) => serializer.serialize_i64(*value),
            Self::Float(value) => {
                if !value.is_finite() {
                    return Err(serde::ser::Error::custom(
                        "nonfinite parameter values cannot be serialized",
                    ));
                }
                serializer.serialize_f64(*value)
            }
            Self::Bool(value) => serializer.serialize_bool(*value),
            Self::Text(value) => serializer.serialize_str(value),
        }
    }
}

impl<'de> Deserialize<'de> for ParameterValue {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct ParameterVisitor;

        impl Visitor<'_> for ParameterVisitor {
            type Value = ParameterValue;

            fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                formatter.write_str("an integer, finite float, boolean, or text parameter")
            }

            fn visit_bool<E: de::Error>(self, value: bool) -> Result<Self::Value, E> {
                Ok(ParameterValue::Bool(value))
            }

            fn visit_i64<E: de::Error>(self, value: i64) -> Result<Self::Value, E> {
                Ok(ParameterValue::Integer(value))
            }

            fn visit_u64<E: de::Error>(self, value: u64) -> Result<Self::Value, E> {
                i64::try_from(value)
                    .map(ParameterValue::Integer)
                    .map_err(|_| E::custom("integer parameter exceeds the signed 64-bit range"))
            }

            fn visit_f64<E: de::Error>(self, value: f64) -> Result<Self::Value, E> {
                if !value.is_finite() {
                    return Err(E::custom("parameter must be finite"));
                }
                Ok(ParameterValue::Float(value))
            }

            fn visit_str<E: de::Error>(self, value: &str) -> Result<Self::Value, E> {
                Ok(ParameterValue::Text(value.to_owned()))
            }

            fn visit_string<E: de::Error>(self, value: String) -> Result<Self::Value, E> {
                Ok(ParameterValue::Text(value))
            }
        }

        deserializer.deserialize_any(ParameterVisitor)
    }
}

/// Ordered, named workload parameters stored separately from the benchmark
/// identifier.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct BenchmarkParameters(BTreeMap<String, ParameterValue>);

impl BenchmarkParameters {
    /// Create an empty parameter collection.
    pub fn new() -> Self {
        Self::default()
    }

    /// Insert or replace a named parameter and return the collection for chaining.
    pub fn with(mut self, name: impl Into<String>, value: impl Into<ParameterValue>) -> Self {
        self.0.insert(name.into(), value.into());
        self
    }

    /// Set a named parameter, replacing any value already stored under that name.
    pub fn insert(&mut self, name: impl Into<String>, value: impl Into<ParameterValue>) {
        self.0.insert(name.into(), value.into());
    }

    /// Look up a parameter by its exact name.
    pub fn get(&self, name: &str) -> Option<&ParameterValue> {
        self.0.get(name)
    }

    /// Read an integer parameter without coercing other types.
    pub fn integer(&self, name: &str) -> Option<i64> {
        self.get(name).and_then(ParameterValue::as_integer)
    }

    /// Read a floating point parameter without coercing other types.
    pub fn float(&self, name: &str) -> Option<f64> {
        self.get(name).and_then(ParameterValue::as_float)
    }

    /// Read a boolean parameter without coercing other types.
    pub fn boolean(&self, name: &str) -> Option<bool> {
        self.get(name).and_then(ParameterValue::as_bool)
    }

    /// Borrow a text parameter without coercing other types.
    pub fn text(&self, name: &str) -> Option<&str> {
        self.get(name).and_then(ParameterValue::as_text)
    }

    /// Iterate over parameter names and values in lexical name order.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &ParameterValue)> {
        self.0.iter().map(|(name, value)| (name.as_str(), value))
    }

    /// Validate names and values before use or serialization.
    /// Names must contain 1 to 64 lowercase ASCII letters or underscores; floats must be finite.
    pub fn validate(&self) -> Result<(), SettingsError> {
        for (name, value) in &self.0 {
            validate_parameter_name(name)?;
            value.validate()?;
        }
        Ok(())
    }

    /// Serialize parameters in name order for stable comparisons; return an empty object if serialization fails.
    pub fn canonical_json(&self) -> String {
        serde_json::to_string(&self.0).unwrap_or_else(|_| "{}".to_owned())
    }
}

impl From<i64> for ParameterValue {
    fn from(value: i64) -> Self {
        Self::Integer(value)
    }
}

impl From<u32> for ParameterValue {
    fn from(value: u32) -> Self {
        Self::Integer(i64::from(value))
    }
}

impl From<u64> for ParameterValue {
    fn from(value: u64) -> Self {
        Self::Integer(i64::try_from(value).unwrap_or(i64::MAX))
    }
}

impl From<usize> for ParameterValue {
    fn from(value: usize) -> Self {
        Self::Integer(i64::try_from(value).unwrap_or(i64::MAX))
    }
}

impl From<f64> for ParameterValue {
    fn from(value: f64) -> Self {
        Self::Float(value)
    }
}

impl From<bool> for ParameterValue {
    fn from(value: bool) -> Self {
        Self::Bool(value)
    }
}

impl From<&str> for ParameterValue {
    fn from(value: &str) -> Self {
        Self::Text(value.to_owned())
    }
}

impl From<String> for ParameterValue {
    fn from(value: String) -> Self {
        Self::Text(value)
    }
}

/// Maximum number of adaptive timing samples when a report does not record one.
pub const DEFAULT_MAX_SAMPLES: u32 = 21;
/// Default time budget for adaptive timing sampling, in nanoseconds.
pub const DEFAULT_SAMPLING_BUDGET_NS: u64 = 15_000_000_000;
/// Default relative standard error target for adaptive timing sampling.
pub const DEFAULT_RELATIVE_SAMPLE_ERROR: f64 = 0.05;

/// Effective settings passed to a benchmark executable.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorkloadSettings {
    /// Duration of one logical interpolation tick in nanoseconds.
    pub logical_tick_ns: u64,
    /// Time budget evaluated for each logical tick, in nanoseconds.
    pub execution_budget_ns: u64,
    /// Number of operations run before measurement in each repetition.
    pub warmup_operations: u64,
    /// Number of measured operations per repetition.
    pub iterations: u64,
    /// Number of measurement repetitions.
    pub repetitions: u32,
    /// Number of operations grouped for measurement.
    pub batch_size: u64,
    /// Seed used to reproduce workload generation.
    pub seed: u64,
    /// Upper bound on simulated workload duration in nanoseconds.
    pub max_workload_duration_ns: u64,
    /// Maximum number of timing samples the adaptive sampler may acquire.
    #[serde(default = "default_max_samples")]
    pub max_samples: u32,
    /// Upper bound on elapsed time spent acquiring timing samples.
    #[serde(default = "default_sampling_budget_ns")]
    pub sampling_budget_ns: u64,
    /// Relative standard error at which adaptive sampling may stop early.
    #[serde(default = "default_relative_sample_error")]
    pub relative_sample_error: f64,
}

impl WorkloadSettings {
    /// Convert the logical tick duration from nanoseconds to a Duration.
    pub fn tick(&self) -> Duration {
        Duration::from_nanos(self.logical_tick_ns)
    }

    /// Convert the execution budget from nanoseconds to a Duration.
    pub fn budget(&self) -> Duration {
        Duration::from_nanos(self.execution_budget_ns)
    }

    /// Return the saturating sum of warm-up and measured operations for one repetition.
    pub fn planned_operations(&self) -> u64 {
        self.warmup_operations.saturating_add(self.iterations)
    }

    /// Require positive counts and durations, a valid adaptive sample range,
    /// and a finite relative-error target. Warm-up may be zero.
    pub fn validate(&self) -> Result<(), SettingsError> {
        for (name, value) in [
            ("iterations", self.iterations),
            ("repetitions", u64::from(self.repetitions)),
            ("batch_size", self.batch_size),
            ("logical_tick_ns", self.logical_tick_ns),
            ("execution_budget_ns", self.execution_budget_ns),
            ("max_workload_duration_ns", self.max_workload_duration_ns),
        ] {
            if value == 0 {
                return Err(SettingsError::InvalidSettings(format!(
                    "{name} must be positive"
                )));
            }
        }
        if self.max_samples < self.repetitions {
            return Err(SettingsError::InvalidSettings(format!(
                "max_samples ({}) must not be smaller than repetitions ({})",
                self.max_samples, self.repetitions
            )));
        }
        if !self.relative_sample_error.is_finite()
            || self.relative_sample_error <= 0.0
            || self.relative_sample_error >= 1.0
        {
            return Err(SettingsError::InvalidSettings(format!(
                "relative_sample_error must be a fraction in (0, 1), got {}",
                self.relative_sample_error
            )));
        }
        Ok(())
    }
}

fn default_max_samples() -> u32 {
    DEFAULT_MAX_SAMPLES
}

fn default_sampling_budget_ns() -> u64 {
    DEFAULT_SAMPLING_BUDGET_NS
}

fn default_relative_sample_error() -> f64 {
    DEFAULT_RELATIVE_SAMPLE_ERROR
}

fn validate_parameter_name(name: &str) -> Result<(), SettingsError> {
    if name.is_empty()
        || name.len() > 64
        || !name
            .chars()
            .all(|character| character.is_ascii_lowercase() || character == '_')
    {
        return Err(SettingsError::InvalidParameterName(name.to_owned()));
    }
    Ok(())
}

/// Rejected parameter or workload settings.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum SettingsError {
    #[error("invalid parameter name: {0}")]
    /// A name is empty, exceeds 64 bytes, or contains characters other than lowercase ASCII letters and underscores.
    InvalidParameterName(String),
    #[error("parameter value must be finite, got {0}")]
    /// A floating point parameter contains NaN or infinity.
    NonFiniteParameter(f64),
    #[error("invalid workload settings: {0}")]
    /// A workload setting violates a required constraint; contains the diagnostic.
    InvalidSettings(String),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parameters_round_trip_canonically_and_reject_nonfinite_values() {
        let parameters = BenchmarkParameters::new()
            .with("axis_count", 3_i64)
            .with("phase", "cruise");
        let json = parameters.canonical_json();
        let decoded: BenchmarkParameters = serde_json::from_str(&json).expect("round trip");
        assert_eq!(decoded, parameters);
        assert!(matches!(
            BenchmarkParameters::new().with("x", f64::NAN).validate(),
            Err(SettingsError::NonFiniteParameter(_))
        ));
    }

    #[test]
    fn settings_require_positive_counts() {
        let settings = WorkloadSettings {
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 1_000_000,
            warmup_operations: 1,
            iterations: 1,
            repetitions: 1,
            batch_size: 1,
            seed: 1,
            max_workload_duration_ns: 1_000_000,
            max_samples: 3,
            sampling_budget_ns: 1_000_000,
            relative_sample_error: 0.05,
        };
        assert!(settings.validate().is_ok());
        let mut invalid = settings.clone();
        invalid.iterations = 0;
        assert!(invalid.validate().is_err());
        let mut invalid = settings;
        invalid.max_samples = 0;
        assert!(invalid.validate().is_err());
    }
}
