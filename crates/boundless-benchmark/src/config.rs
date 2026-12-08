//! Benchmark profiles, configuration files, and regression policy.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Default on-disk benchmark history directory, relative to the invoked directory.
pub const DEFAULT_STORAGE_DIR: &str = ".benchmarks";
/// Upper bound on planned warm-up plus measured operations across repetitions.
pub const MAX_TOTAL_OPERATIONS: u64 = 5_000_000;

/// Named measurement profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Profile {
    Smoke,
    Standard,
    Extended,
}

impl Profile {
    /**
     * Parse a profile name from command-line or configuration text.
     */
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "smoke" => Some(Self::Smoke),
            "standard" => Some(Self::Standard),
            "extended" => Some(Self::Extended),
            _ => None,
        }
    }

    /**
     * Return the stable lowercase profile name.
     */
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

/// A measurement mode with distinct isolation and reporting semantics.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MeasurementMode {
    Latency,
    Throughput,
    Allocations,
}

impl MeasurementMode {
    /**
     * Parse a mode name from command-line or configuration text.
     */
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "latency" => Some(Self::Latency),
            "throughput" => Some(Self::Throughput),
            "allocations" => Some(Self::Allocations),
            _ => None,
        }
    }

    /**
     * Return the stable lowercase mode name.
     */
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Latency => "latency",
            Self::Throughput => "throughput",
            Self::Allocations => "allocations",
        }
    }
}

impl std::fmt::Display for MeasurementMode {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(self.as_str())
    }
}

/// Whether performance regressions block command success.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PolicyMode {
    Warn,
    Strict,
}

impl PolicyMode {
    /**
     * Parse a policy mode from command-line or configuration text.
     */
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

/// Relative and absolute tolerance for one comparable metric.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Threshold {
    pub relative: f64,
    pub absolute: f64,
}

impl Threshold {
    /**
     * Construct a threshold with nonnegative tolerances.
     */
    pub fn new(relative: f64, absolute: f64) -> Result<Self, ConfigError> {
        let threshold = Self { relative, absolute };
        threshold.validate()?;
        Ok(threshold)
    }

    /**
     * Reject nonfinite or negative tolerances.
     */
    pub fn validate(&self) -> Result<(), ConfigError> {
        if !self.relative.is_finite()
            || !self.absolute.is_finite()
            || self.relative < 0.0
            || self.absolute < 0.0
        {
            return Err(ConfigError::InvalidThreshold {
                relative: self.relative,
                absolute: self.absolute,
            });
        }
        Ok(())
    }
}

/// Configurable thresholds with per-category and per-benchmark overrides.
#[derive(Clone, Debug, PartialEq)]
pub struct RegressionPolicy {
    pub mode: PolicyMode,
    pub defaults: BTreeMap<String, Threshold>,
    pub categories: BTreeMap<String, BTreeMap<String, Threshold>>,
    pub benchmarks: BTreeMap<String, BTreeMap<String, Threshold>>,
}

impl Default for RegressionPolicy {
    /**
     * Use the documented initial policy and warning-only mode.
     */
    fn default() -> Self {
        Self {
            mode: PolicyMode::Warn,
            defaults: default_thresholds(),
            categories: BTreeMap::new(),
            benchmarks: BTreeMap::new(),
        }
    }
}

impl RegressionPolicy {
    /**
     * Resolve the threshold for a metric, preferring an exact benchmark
     * override, then a category override, then the policy default.
     */
    pub fn threshold(&self, metric: &str, category: &str, benchmark_id: &str) -> Threshold {
        self.benchmarks
            .get(benchmark_id)
            .and_then(|metrics| metrics.get(metric))
            .or_else(|| {
                self.categories
                    .get(category)
                    .and_then(|metrics| metrics.get(metric))
            })
            .or_else(|| self.defaults.get(metric))
            .copied()
            .unwrap_or(Threshold {
                relative: 0.0,
                absolute: 0.0,
            })
    }

    /**
     * Validate every configured threshold.
     */
    pub fn validate(&self) -> Result<(), ConfigError> {
        for threshold in self
            .defaults
            .values()
            .chain(self.categories.values().flat_map(BTreeMap::values))
            .chain(self.benchmarks.values().flat_map(BTreeMap::values))
        {
            threshold.validate()?;
        }
        for category in self.categories.keys() {
            validate_text_identifier("category", category)?;
        }
        for benchmark in self.benchmarks.keys() {
            validate_filter(benchmark)?;
        }
        Ok(())
    }
}

/**
 * Policy metrics used by the comparison engine and documented defaults.
 */
pub mod metric_keys {
    pub const LATENCY_MEDIAN: &str = "latency_median";
    pub const LATENCY_P95: &str = "latency_p95";
    pub const LATENCY_P99: &str = "latency_p99";
    pub const THROUGHPUT: &str = "throughput_ops_per_second";
    pub const ALLOCATIONS: &str = "allocations_per_operation";
    pub const BUDGET_OVERRUNS: &str = "budget_overruns_per_operation";
}

/**
 * Build the documented initial threshold table.
 */
fn default_thresholds() -> BTreeMap<String, Threshold> {
    BTreeMap::from([
        (
            metric_keys::LATENCY_MEDIAN.to_owned(),
            Threshold {
                relative: 0.10,
                absolute: 50.0,
            },
        ),
        (
            metric_keys::LATENCY_P95.to_owned(),
            Threshold {
                relative: 0.15,
                absolute: 100.0,
            },
        ),
        (
            metric_keys::LATENCY_P99.to_owned(),
            Threshold {
                relative: 0.20,
                absolute: 200.0,
            },
        ),
        (
            metric_keys::THROUGHPUT.to_owned(),
            Threshold {
                relative: 0.10,
                absolute: 0.0,
            },
        ),
        (
            metric_keys::ALLOCATIONS.to_owned(),
            Threshold {
                relative: 0.0,
                absolute: 0.0,
            },
        ),
        (
            metric_keys::BUDGET_OVERRUNS.to_owned(),
            Threshold {
                relative: 0.0,
                absolute: 0.0,
            },
        ),
    ])
}

/// Complete benchmark execution configuration.
#[derive(Clone, Debug, PartialEq)]
pub struct BenchmarkConfig {
    pub profile: Profile,
    pub filters: Vec<String>,
    pub modes: Vec<MeasurementMode>,
    pub warmup_operations: u64,
    pub iterations: u64,
    pub repetitions: u32,
    pub batch_size: u64,
    pub seed: u64,
    pub logical_tick_ns: u64,
    pub execution_budget_ns: u64,
    pub max_workload_duration_ns: u64,
    pub storage_dir: PathBuf,
    pub environment_id: String,
    pub policy: RegressionPolicy,
    /// Settings explicitly selected on the command line; these override
    /// definition-level measurement defaults.
    pub explicit: BTreeSet<String>,
}

impl BenchmarkConfig {
    /**
     * Construct the compiled-in defaults for a named profile.
     */
    pub fn for_profile(profile: Profile) -> Self {
        let (warmup_operations, iterations, repetitions, batch_size, max_duration_s) = match profile
        {
            Profile::Smoke => (100, 1_000, 1, 100, 60),
            Profile::Standard => (1_000, 10_000, 7, 1_000, 3_600),
            Profile::Extended => (10_000, 100_000, 7, 10_000, 7_200),
        };
        Self {
            profile,
            filters: Vec::new(),
            modes: vec![MeasurementMode::Latency, MeasurementMode::Throughput],
            warmup_operations,
            iterations,
            repetitions,
            batch_size,
            seed: 0x5EED_5EED_5EED_5EED,
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 1_000_000,
            max_workload_duration_ns: max_duration_s * 1_000_000_000,
            storage_dir: PathBuf::from(DEFAULT_STORAGE_DIR),
            environment_id: "local-development".to_owned(),
            policy: RegressionPolicy::default(),
            explicit: BTreeSet::new(),
        }
    }

    /**
     * Load a documented TOML configuration file and apply the selected profile.
     */
    pub fn load(path: impl AsRef<Path>, profile: Profile) -> Result<Self, ConfigError> {
        let text = std::fs::read_to_string(path)?;
        Self::from_toml(&text, profile)
    }

    /**
     * Parse a TOML configuration document, applying values over profile defaults.
     */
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
        if let Some(storage_dir) = file.storage_dir {
            config.storage_dir = PathBuf::from(storage_dir);
        }
        if let Some(modes) = file.modes {
            config.modes = modes;
        }
        if let Some(filters) = file.filters {
            config.filters = filters;
        }
        if let Some(seed) = file.seed {
            config.seed = seed;
        }
        if let Some(mode) = file.policy.mode {
            config.policy.mode = mode;
        }
        if let Some(defaults) = file.policy.defaults {
            config.policy.defaults.extend(defaults);
        }
        config.policy.categories.extend(file.policy.categories);
        config.policy.benchmarks.extend(file.policy.benchmarks);
        config.validate()?;
        Ok(config)
    }

    /**
     * Reject values that could produce zero samples, overflow, or unbounded work.
     */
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
        ] {
            if value == 0 {
                return Err(ConfigError::ZeroValue { name });
            }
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
        if self.modes.is_empty() {
            return Err(ConfigError::NoMeasurementModes);
        }
        let mut unique = BTreeSet::new();
        for mode in &self.modes {
            if !unique.insert(*mode) {
                return Err(ConfigError::DuplicateMeasurementMode(*mode));
            }
        }
        for filter in &self.filters {
            validate_filter(filter)?;
        }
        validate_text_identifier("environment", &self.environment_id)?;
        if self.storage_dir.as_os_str().is_empty() {
            return Err(ConfigError::EmptyStorageDirectory);
        }
        self.policy.validate()?;
        Ok(())
    }

    /**
     * Report whether one setting was explicitly selected by the caller.
     */
    pub fn is_explicit(&self, setting: &str) -> bool {
        self.explicit.contains(setting)
    }

    /**
     * Return the per-repetition operation allowance including warm-up.
     */
    pub fn planned_operations(&self) -> u64 {
        self.warmup_operations.saturating_add(self.iterations)
    }
}

/// Invalid configuration or configuration file content.
#[derive(Debug, Error)]
pub enum ConfigError {
    #[error("could not read configuration: {0}")]
    Io(#[from] std::io::Error),
    #[error("invalid TOML configuration: {message}")]
    Toml { message: String },
    #[error("{name} must be greater than zero")]
    ZeroValue { name: &'static str },
    #[error("benchmark configuration exceeds the {MAX_TOTAL_OPERATIONS}-operation cap: {0}")]
    TooManyOperations(u64),
    #[error("operation count arithmetic overflowed")]
    OperationCountOverflow,
    #[error("maximum workload duration must not be shorter than one logical tick")]
    MaxDurationTooSmall,
    #[error("at least one measurement mode is required")]
    NoMeasurementModes,
    #[error("measurement mode {0} is configured more than once")]
    DuplicateMeasurementMode(MeasurementMode),
    #[error("invalid {kind} identifier: {value:?}")]
    InvalidIdentifier { kind: &'static str, value: String },
    #[error("invalid threshold relative={relative} absolute={absolute}")]
    InvalidThreshold { relative: f64, absolute: f64 },
    #[error("the storage directory must not be empty")]
    EmptyStorageDirectory,
}

#[derive(Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct ConfigFile {
    #[serde(default)]
    profiles: BTreeMap<String, ProfileFile>,
    environment_id: Option<String>,
    storage_dir: Option<String>,
    modes: Option<Vec<MeasurementMode>>,
    filters: Option<Vec<String>>,
    seed: Option<u64>,
    #[serde(default)]
    policy: PolicyFile,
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
}

impl ProfileFile {
    /**
     * Apply only the fields present in the configuration document.
     */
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
    }
}

#[derive(Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct PolicyFile {
    mode: Option<PolicyMode>,
    defaults: Option<BTreeMap<String, Threshold>>,
    #[serde(default)]
    categories: BTreeMap<String, BTreeMap<String, Threshold>>,
    #[serde(default)]
    benchmarks: BTreeMap<String, BTreeMap<String, Threshold>>,
}

/**
 * Validate a filter pattern used to select benchmark identifiers.
 */
pub fn validate_filter(filter: &str) -> Result<(), ConfigError> {
    if filter.is_empty()
        || filter.len() > 128
        || !filter
            .chars()
            .all(|character| character.is_ascii_alphanumeric() || "._-".contains(character))
    {
        return Err(ConfigError::InvalidIdentifier {
            kind: "benchmark filter",
            value: filter.to_owned(),
        });
    }
    Ok(())
}

/**
 * Reject identifiers that are empty, overly long, or unsafe in a path segment.
 */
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
    fn rejects_zero_sample_counts() {
        let mut config = BenchmarkConfig::for_profile(Profile::Smoke);
        config.iterations = 0;
        assert!(matches!(
            config.validate(),
            Err(ConfigError::ZeroValue { name: "iterations" })
        ));
        config.iterations = 1;
        config.repetitions = 0;
        assert!(matches!(
            config.validate(),
            Err(ConfigError::ZeroValue {
                name: "repetitions"
            })
        ));
    }

    #[test]
    fn rejects_unbounded_operation_counts() {
        let mut config = BenchmarkConfig::for_profile(Profile::Smoke);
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
environment_id = "bench-01"
storage_dir = "/tmp/results"

[profiles.smoke]
iterations = 25
repetitions = 2
logical_tick_ns = 250000

[policy]
mode = "strict"

[policy.defaults.latency_median]
relative = 0.5
absolute = 10.0

[policy.categories.execution]
latency_p99 = { relative = 0.3, absolute = 500.0 }
"#,
            Profile::Smoke,
        )
        .expect("config");
        assert_eq!(config.iterations, 25);
        assert_eq!(config.repetitions, 2);
        assert_eq!(config.logical_tick_ns, 250_000);
        assert_eq!(config.environment_id, "bench-01");
        assert_eq!(config.policy.mode, PolicyMode::Strict);
        assert_eq!(
            config
                .policy
                .threshold(metric_keys::LATENCY_MEDIAN, "execution", "execution.linear"),
            Threshold {
                relative: 0.5,
                absolute: 10.0
            }
        );
        assert_eq!(
            config
                .policy
                .threshold(metric_keys::LATENCY_P99, "execution", "execution.linear"),
            Threshold {
                relative: 0.3,
                absolute: 500.0
            }
        );
    }

    #[test]
    fn rejects_unsafe_environment_identifier() {
        let mut config = BenchmarkConfig::for_profile(Profile::Smoke);
        config.environment_id = "../escape".to_owned();
        assert!(matches!(
            config.validate(),
            Err(ConfigError::InvalidIdentifier {
                kind: "environment",
                ..
            })
        ));
    }

    #[test]
    fn rejects_duplicate_modes() {
        let mut config = BenchmarkConfig::for_profile(Profile::Smoke);
        config.modes.push(MeasurementMode::Latency);
        assert!(matches!(
            config.validate(),
            Err(ConfigError::DuplicateMeasurementMode(
                MeasurementMode::Latency
            ))
        ));
    }
}
