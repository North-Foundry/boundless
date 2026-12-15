//! Benchmark profiles, configuration files, and regression policy mode.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Upper bound on planned warm-up plus measured operations across repetitions.
pub const MAX_TOTAL_OPERATIONS: u64 = 5_000_000;

/// Named measurement profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Profile {
    /// Small, quick run intended to check the benchmark setup.
    Smoke,
    /// Default measurement profile for routine comparisons.
    Standard,
    /// Larger measurement profile for more extensive sampling.
    Extended,
}

impl Profile {
    /// Recognize an exact lowercase profile name, returning None for unknown names.
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "smoke" => Some(Self::Smoke),
            "standard" => Some(Self::Standard),
            "extended" => Some(Self::Extended),
            _ => None,
        }
    }

    /// Return the lowercase name used in configuration and serialized profiles.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Smoke => "smoke",
            Self::Standard => "standard",
            Self::Extended => "extended",
        }
    }
}

impl std::fmt::Display for Profile {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(self.as_str())
    }
}

/// Whether performance regressions block command success.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PolicyMode {
    /// Report regressions without making them a blocking failure.
    Warn,
    /// Treat a regression as a command failure.
    Strict,
}

impl PolicyMode {
    /// Recognize an exact lowercase policy name, returning None for unknown names.
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "warn" => Some(Self::Warn),
            "strict" => Some(Self::Strict),
            _ => None,
        }
    }
}

impl std::fmt::Display for PolicyMode {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::Warn => "warn",
            Self::Strict => "strict",
        })
    }
}

/// Complete benchmark execution configuration.
#[derive(Clone, Debug, PartialEq)]
pub struct BenchmarkConfig {
    /// Named set of measurement defaults used to initialize the configuration.
    pub profile: Profile,
    /// Controls whether a detected regression makes the command fail.
    pub policy: PolicyMode,
    /// Number of unmeasured operations performed before each repetition.
    pub warmup_operations: u64,
    /// Number of measured operations per repetition.
    pub iterations: u64,
    /// Number of independent measurement repetitions.
    pub repetitions: u32,
    /// Number of operations grouped into one measurement batch.
    pub batch_size: u64,
    /// Deterministic seed supplied to workload generation.
    pub seed: u64,
    /// Logical interpolation tick duration in nanoseconds.
    pub logical_tick_ns: u64,
    /// Execution time budget evaluated per logical tick, in nanoseconds.
    pub execution_budget_ns: u64,
    /// Maximum simulated workload duration in nanoseconds.
    pub max_workload_duration_ns: u64,
    /// Maximum number of adaptive timing samples.
    pub max_samples: u32,
    /// Upper bound on adaptive timing sample acquisition time, in nanoseconds.
    pub sampling_budget_ns: u64,
    /// Relative standard error target for adaptive timing sampling.
    pub relative_sample_error: f64,
    /// Hard per-worker process timeout, in milliseconds.
    pub process_timeout_ms: u64,
    /// Stable, path safe label identifying the measurement environment.
    pub environment_id: String,
    /// Settings explicitly selected on the command line; these override
    /// definition-level measurement defaults.
    pub explicit: BTreeSet<String>,
}

impl BenchmarkConfig {
    /// Initialize the built-in defaults for the selected measurement profile.
    pub fn for_profile(profile: Profile) -> Self {
        let (
            warmup_operations,
            iterations,
            repetitions,
            batch_size,
            max_samples,
            sampling_budget_ns,
            relative_sample_error,
            process_timeout_ms,
            max_duration_s,
        ) = match profile {
            Profile::Smoke => (100, 1_000, 1, 100, 3, 2_000_000_000, 0.10, 120_000, 60),
            Profile::Standard => (
                1_000,
                10_000,
                7,
                1_000,
                21,
                15_000_000_000,
                0.05,
                600_000,
                3_600,
            ),
            Profile::Extended => (
                10_000,
                100_000,
                7,
                10_000,
                31,
                60_000_000_000,
                0.03,
                1_200_000,
                7_200,
            ),
        };
        Self {
            profile,
            policy: PolicyMode::Warn,
            warmup_operations,
            iterations,
            repetitions,
            batch_size,
            seed: 0x5EED_5EED_5EED_5EED,
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 1_000_000,
            max_workload_duration_ns: max_duration_s * 1_000_000_000,
            max_samples,
            sampling_budget_ns,
            relative_sample_error,
            process_timeout_ms,
            environment_id: "local-development".to_owned(),
            explicit: BTreeSet::new(),
        }
    }

    /// Read TOML from a file and apply the selected profile; report I/O or validation errors.
    pub fn load(path: impl AsRef<Path>, profile: Profile) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path)?;
        Self::from_toml(&text, profile)
    }

    /// Apply TOML overrides to the selected profile defaults and validate the result.
    pub fn from_toml(text: &str, profile: Profile) -> Result<Self, ConfigError> {
        let file: ConfigFile = toml::from_str(text).map_err(|error| ConfigError::Toml {
            message: error.to_string(),
        })?;
        let mut config = Self::for_profile(profile);
        if let Some(section) = file.profiles.get(profile.as_str()) {
            section.apply(&mut config);
        }
        if let Some(environment_id) = file.environment_id {
            config.environment_id = environment_id;
        }
        if let Some(seed) = file.seed {
            config.seed = seed;
        }
        if let Some(policy) = file.policy {
            config.policy = policy;
        }
        config.validate()?;
        Ok(config)
    }

    /// Check count limits, time settings and the environment identifier before execution.
    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.warmup_operations > MAX_TOTAL_OPERATIONS {
            return Err(ConfigError::TooManyOperations(self.warmup_operations));
        }
        for (name, value) in [
            ("iterations", self.iterations),
            ("repetitions", u64::from(self.repetitions)),
            ("batch_size", self.batch_size),
            ("logical_tick_ns", self.logical_tick_ns),
            ("execution_budget_ns", self.execution_budget_ns),
            ("max_workload_duration_ns", self.max_workload_duration_ns),
            ("max_samples", u64::from(self.max_samples)),
            ("sampling_budget_ns", self.sampling_budget_ns),
            ("process_timeout_ms", self.process_timeout_ms),
        ] {
            if value == 0 {
                return Err(ConfigError::ZeroValue { name });
            }
        }
        if self.max_samples < self.repetitions {
            return Err(ConfigError::InvalidSamplePlan(format!(
                "max_samples ({}) must not be smaller than repetitions ({})",
                self.max_samples, self.repetitions
            )));
        }
        if !self.relative_sample_error.is_finite()
            || self.relative_sample_error <= 0.0
            || self.relative_sample_error >= 1.0
        {
            return Err(ConfigError::InvalidSamplePlan(format!(
                "relative_sample_error must be in (0, 1), got {}",
                self.relative_sample_error
            )));
        }
        if self.sampling_budget_ns > self.process_timeout_ms.saturating_mul(1_000_000) {
            return Err(ConfigError::InvalidSamplePlan(format!(
                "sampling budget {} ns exceeds the {} ms process timeout",
                self.sampling_budget_ns, self.process_timeout_ms
            )));
        }
        if self.max_workload_duration_ns < self.logical_tick_ns {
            return Err(ConfigError::MaxDurationTooSmall);
        }
        let per_repetition = self
            .warmup_operations
            .checked_add(self.iterations)
            .ok_or(ConfigError::OperationCountOverflow)?;
        let total = per_repetition
            .checked_mul(u64::from(self.repetitions))
            .ok_or(ConfigError::OperationCountOverflow)?;
        if total > MAX_TOTAL_OPERATIONS {
            return Err(ConfigError::TooManyOperations(total));
        }
        validate_text_identifier("environment", &self.environment_id)?;
        Ok(())
    }

    /// Return whether the command line explicitly selected this setting.
    pub fn is_explicit(&self, setting: &str) -> bool {
        self.explicit.contains(setting)
    }

    /// Return the saturating sum of warm-up and measured operations for one repetition.
    pub fn planned_operations(&self) -> u64 {
        self.warmup_operations.saturating_add(self.iterations)
    }
}

/// Invalid configuration or configuration file content.
#[derive(Debug, Error)]
pub enum ConfigError {
    #[error("could not read configuration: {0}")]
    /// The configuration file could not be read; contains the underlying I/O error.
    Io(#[from] std::io::Error),
    #[error("invalid TOML configuration: {message}")]
    /// The TOML document could not be decoded.
    Toml {
        /// Diagnostic from the TOML decoder.
        message: String,
    },
    #[error("{name} must be greater than zero")]
    /// A setting that requires a positive value was zero.
    ZeroValue {
        /// Setting that must be greater than zero.
        name: &'static str,
    },
    #[error("benchmark configuration exceeds the {MAX_TOTAL_OPERATIONS}-operation cap: {0}")]
    /// The requested operation count exceeds the configured hard cap; contains the count.
    TooManyOperations(u64),
    #[error("operation count arithmetic overflowed")]
    /// Computing the total operations across repetitions overflowed.
    OperationCountOverflow,
    #[error("maximum workload duration must not be shorter than one logical tick")]
    /// The workload duration limit is shorter than one logical tick.
    MaxDurationTooSmall,
    #[error("invalid adaptive sampling plan: {0}")]
    /// Adaptive sampling counts, budget or target are inconsistent.
    InvalidSamplePlan(String),
    #[error("invalid {kind} identifier: {value:?}")]
    /// An identifier contains disallowed characters or has an invalid length.
    InvalidIdentifier {
        /// Category of identifier that failed validation.
        kind: &'static str,
        /// Identifier text that failed validation.
        value: String,
    },
}

#[derive(Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct ConfigFile {
    #[serde(default)]
    profiles: BTreeMap<String, ProfileFile>,
    environment_id: Option<String>,
    seed: Option<u64>,
    policy: Option<PolicyMode>,
}

#[derive(Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct ProfileFile {
    warmup_operations: Option<u64>,
    iterations: Option<u64>,
    repetitions: Option<u32>,
    batch_size: Option<u64>,
    logical_tick_ns: Option<u64>,
    execution_budget_ns: Option<u64>,
    max_workload_duration_ns: Option<u64>,
    max_samples: Option<u32>,
    sampling_budget_ns: Option<u64>,
    relative_sample_error: Option<f64>,
    process_timeout_ms: Option<u64>,
}

impl ProfileFile {
    fn apply(&self, config: &mut BenchmarkConfig) {
        if let Some(value) = self.warmup_operations {
            config.warmup_operations = value;
        }
        if let Some(value) = self.iterations {
            config.iterations = value;
        }
        if let Some(value) = self.repetitions {
            config.repetitions = value;
        }
        if let Some(value) = self.batch_size {
            config.batch_size = value;
        }
        if let Some(value) = self.logical_tick_ns {
            config.logical_tick_ns = value;
        }
        if let Some(value) = self.execution_budget_ns {
            config.execution_budget_ns = value;
        }
        if let Some(value) = self.max_workload_duration_ns {
            config.max_workload_duration_ns = value;
        }
        if let Some(value) = self.max_samples {
            config.max_samples = value;
        }
        if let Some(value) = self.sampling_budget_ns {
            config.sampling_budget_ns = value;
        }
        if let Some(value) = self.relative_sample_error {
            config.relative_sample_error = value;
        }
        if let Some(value) = self.process_timeout_ms {
            config.process_timeout_ms = value;
        }
    }
}

/// Reject identifiers that are empty, overly long, or unsafe in a path segment.
pub fn validate_text_identifier(kind: &'static str, value: &str) -> Result<(), ConfigError> {
    if value.is_empty()
        || value.len() > 128
        || value == "."
        || value == ".."
        || !value
            .chars()
            .all(|character| character.is_ascii_alphanumeric() || "._-".contains(character))
    {
        return Err(ConfigError::InvalidIdentifier {
            kind,
            value: value.to_owned(),
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn profiles_use_documented_defaults() {
        let smoke = BenchmarkConfig::for_profile(Profile::Smoke);
        let standard = BenchmarkConfig::for_profile(Profile::Standard);
        let extended = BenchmarkConfig::for_profile(Profile::Extended);
        assert_eq!(
            (smoke.warmup_operations, smoke.iterations, smoke.repetitions),
            (100, 1_000, 1)
        );
        assert_eq!(
            (
                standard.warmup_operations,
                standard.iterations,
                standard.repetitions
            ),
            (1_000, 10_000, 7)
        );
        assert_eq!(
            (
                extended.warmup_operations,
                extended.iterations,
                extended.repetitions
            ),
            (10_000, 100_000, 7)
        );
    }

    #[test]
    fn rejects_zero_sample_counts_and_unbounded_work() {
        let mut config = BenchmarkConfig::for_profile(Profile::Smoke);
        config.iterations = 0;
        assert!(matches!(
            config.validate(),
            Err(ConfigError::ZeroValue { name: "iterations" })
        ));
        config.iterations = MAX_TOTAL_OPERATIONS;
        config.repetitions = 2;
        assert!(matches!(
            config.validate(),
            Err(ConfigError::TooManyOperations(_))
        ));
    }

    #[test]
    fn parses_toml_overrides() {
        let config = BenchmarkConfig::from_toml(
            r#"
environment_id = "ci"
policy = "strict"

[profiles.smoke]
iterations = 50
repetitions = 3
"#,
            Profile::Smoke,
        )
        .expect("config");
        assert_eq!(config.iterations, 50);
        assert_eq!(config.repetitions, 3);
        assert_eq!(config.environment_id, "ci");
        assert_eq!(config.policy, PolicyMode::Strict);
    }
}
