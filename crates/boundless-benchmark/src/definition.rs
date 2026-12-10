//! Human-readable `.bldb` benchmark definitions and historical checkpoints.
//!
//! One definition binds a registered Rust workload, its parameters, measurement
//! settings, and an ordered list of historical Git checkpoints. Definitions are
//! declarative: no shell commands or executable preparation steps are accepted.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::config::{BenchmarkConfig, MeasurementMode};
use crate::registry::{BenchmarkParameters, ParameterValue, WorkloadSettings};

/// Supported definition document schema.
pub const DEFINITION_SCHEMA_VERSION: u32 = 1;
/// Reserved automatic checkpoint name.
pub const HEAD_CHECKPOINT: &str = "HEAD";
/// Reserved working-tree checkpoint name.
pub const WORKTREE_CHECKPOINT: &str = "WORKTREE";

/// One ordered historical checkpoint.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BenchmarkCheckpoint {
    pub name: String,
    pub git: String,
    #[serde(default)]
    pub annotation: Option<String>,
    #[serde(default)]
    pub comment: Option<String>,
}

/// One parsed definition file.
#[derive(Clone, Debug, PartialEq)]
pub struct BenchmarkDefinition {
    pub path: PathBuf,
    pub title: String,
    pub description: String,
    pub workload_id: String,
    pub workload_version: u32,
    pub parameters: BenchmarkParameters,
    pub measurement: MeasurementOverrides,
    pub checkpoints: Vec<BenchmarkCheckpoint>,
    pub fingerprint: String,
}

/// Per-definition measurement values; omitted entries inherit the profile.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MeasurementOverrides {
    pub warmup_operations: Option<u64>,
    pub iterations: Option<u64>,
    pub repetitions: Option<u32>,
    pub batch_size: Option<u64>,
    pub logical_tick_ns: Option<u64>,
    pub execution_budget_ns: Option<u64>,
    pub max_workload_duration_ns: Option<u64>,
    pub seed: Option<u64>,
    pub modes: Option<Vec<MeasurementMode>>,
}

/// Concrete measurement request sent to a worker.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ResolvedMeasurement {
    pub settings: WorkloadSettings,
    pub modes: Vec<MeasurementMode>,
}

impl MeasurementOverrides {
    /**
     * Apply definition overrides over the profile configuration.
     */
    pub fn resolve(
        &self,
        config: &BenchmarkConfig,
    ) -> Result<ResolvedMeasurement, DefinitionError> {
        let settings = WorkloadSettings {
            logical_tick_ns: choose(
                config,
                "logical_tick_ns",
                self.logical_tick_ns,
                config.logical_tick_ns,
            ),
            execution_budget_ns: choose(
                config,
                "execution_budget_ns",
                self.execution_budget_ns,
                config.execution_budget_ns,
            ),
            warmup_operations: choose(
                config,
                "warmup_operations",
                self.warmup_operations,
                config.warmup_operations,
            ),
            iterations: choose(config, "iterations", self.iterations, config.iterations),
            repetitions: choose(config, "repetitions", self.repetitions, config.repetitions),
            batch_size: choose(config, "batch_size", self.batch_size, config.batch_size),
            seed: choose(config, "seed", self.seed, config.seed),
            max_workload_duration_ns: choose(
                config,
                "max_workload_duration_ns",
                self.max_workload_duration_ns,
                config.max_workload_duration_ns,
            ),
        };
        settings
            .validate()
            .map_err(|error| DefinitionError::InvalidMeasurement(error.to_string()))?;
        let modes = if config.is_explicit("modes") {
            config.modes.clone()
        } else {
            self.modes.clone().unwrap_or_else(|| config.modes.clone())
        };
        if modes.is_empty() {
            return Err(DefinitionError::InvalidMeasurement(
                "at least one measurement mode is required".to_owned(),
            ));
        }
        let mut unique = BTreeSet::new();
        for mode in &modes {
            if !unique.insert(*mode) {
                return Err(DefinitionError::InvalidMeasurement(format!(
                    "measurement mode {mode} is repeated"
                )));
            }
        }
        let total = settings
            .planned_operations()
            .checked_mul(u64::from(settings.repetitions))
            .ok_or_else(|| {
                DefinitionError::InvalidMeasurement("operation count overflowed".to_owned())
            })?;
        if total > crate::config::MAX_TOTAL_OPERATIONS {
            return Err(DefinitionError::InvalidMeasurement(format!(
                "planned operation count {total} exceeds the {}-operation cap",
                crate::config::MAX_TOTAL_OPERATIONS
            )));
        }
        Ok(ResolvedMeasurement { settings, modes })
    }
}

fn choose<T: Copy>(config: &BenchmarkConfig, key: &str, definition: Option<T>, profile: T) -> T {
    if config.is_explicit(key) {
        profile
    } else {
        definition.unwrap_or(profile)
    }
}

impl BenchmarkDefinition {
    /**
     * Parse one definition file and assign its repository-relative path.
     */
    pub fn parse(path: impl Into<PathBuf>, text: &str) -> Result<Self, DefinitionError> {
        let path = path.into();
        let document: DefinitionDocument =
            toml::from_str(text).map_err(|error| DefinitionError::Toml(error.to_string()))?;
        if document.schema != DEFINITION_SCHEMA_VERSION {
            return Err(DefinitionError::UnsupportedSchema(document.schema));
        }
        if document.title.trim().is_empty() {
            return Err(DefinitionError::InvalidField(
                "title must not be empty".to_owned(),
            ));
        }
        if document.description.trim().is_empty() {
            return Err(DefinitionError::InvalidField(
                "description must not be empty".to_owned(),
            ));
        }
        if document.workload_id.is_empty()
            || !document.workload_id.chars().all(|character| {
                character.is_ascii_lowercase()
                    || character.is_ascii_digit()
                    || "._-".contains(character)
            })
        {
            return Err(DefinitionError::InvalidField(format!(
                "invalid workload identifier {:?}",
                document.workload_id
            )));
        }
        if document.workload_version == 0 {
            return Err(DefinitionError::InvalidField(
                "workload_version must be positive".to_owned(),
            ));
        }
        let parameters = convert_parameters(document.parameters.clone())?;
        parameters
            .validate()
            .map_err(|error| DefinitionError::InvalidField(error.to_string()))?;
        validate_checkpoints(&document.checkpoints)?;
        let fingerprint = format!("{:016x}", fnv1a(text.as_bytes()));
        Ok(Self {
            path,
            title: document.title,
            description: document.description,
            workload_id: document.workload_id,
            workload_version: document.workload_version,
            parameters,
            measurement: document.measurement,
            checkpoints: document.checkpoints,
            fingerprint,
        })
    }

    /**
     * Return the ordered checkpoints with an automatic HEAD entry appended.
     */
    pub fn checkpoints_with_head(&self) -> Vec<BenchmarkCheckpoint> {
        let mut checkpoints = self.checkpoints.clone();
        if !checkpoints
            .iter()
            .any(|checkpoint| checkpoint.name == HEAD_CHECKPOINT)
        {
            checkpoints.push(BenchmarkCheckpoint {
                name: HEAD_CHECKPOINT.to_owned(),
                git: HEAD_CHECKPOINT.to_owned(),
                annotation: Some("current committed revision".to_owned()),
                comment: None,
            });
        }
        checkpoints
    }

    /**
     * Return the identity key used to reject duplicate definitions.
     */
    pub fn identity_key(&self) -> String {
        let measurement = serde_json::to_string(&self.measurement).unwrap_or_default();
        format!(
            "{}@{}|{}|{}",
            self.workload_id,
            self.workload_version,
            self.parameters.canonical_json(),
            measurement,
        )
    }
}

/// A malformed or unsupported definition document.
#[derive(Debug, Error)]
pub enum DefinitionError {
    #[error("could not read benchmark definition: {0}")]
    Io(#[from] std::io::Error),
    #[error("invalid TOML: {0}")]
    Toml(String),
    #[error("unsupported benchmark definition schema {0}")]
    UnsupportedSchema(u32),
    #[error("invalid benchmark definition field: {0}")]
    InvalidField(String),
    #[error("invalid measurement configuration: {0}")]
    InvalidMeasurement(String),
    #[error("parameter {0} has an unsupported TOML value")]
    UnsupportedParameter(String),
    #[error("checkpoint names must be unique; {0} is repeated")]
    DuplicateCheckpoint(String),
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct DefinitionDocument {
    schema: u32,
    title: String,
    description: String,
    workload_id: String,
    workload_version: u32,
    #[serde(default)]
    parameters: toml::Table,
    #[serde(default)]
    measurement: MeasurementOverrides,
    #[serde(default)]
    checkpoints: Vec<BenchmarkCheckpoint>,
}

/**
 * Convert a TOML parameter table into typed benchmark parameters.
 */
fn convert_parameters(table: toml::Table) -> Result<BenchmarkParameters, DefinitionError> {
    let mut parameters = BenchmarkParameters::new();
    for (name, value) in table {
        let value = match value {
            toml::Value::Integer(value) => ParameterValue::Integer(value),
            toml::Value::Float(value) => ParameterValue::Float(value),
            toml::Value::Boolean(value) => ParameterValue::Bool(value),
            toml::Value::String(value) => ParameterValue::Text(value),
            _ => return Err(DefinitionError::UnsupportedParameter(name)),
        };
        parameters.insert(name, value);
    }
    Ok(parameters)
}

/**
 * Validate checkpoint names, references, and ordering.
 */
fn validate_checkpoints(checkpoints: &[BenchmarkCheckpoint]) -> Result<(), DefinitionError> {
    let mut names = BTreeSet::new();
    for checkpoint in checkpoints {
        let name = &checkpoint.name;
        if name.is_empty()
            || name.len() > 64
            || !name
                .chars()
                .all(|character| character.is_ascii_alphanumeric() || "._-".contains(character))
        {
            return Err(DefinitionError::InvalidField(format!(
                "invalid checkpoint name {name:?}"
            )));
        }
        if name == HEAD_CHECKPOINT || name == WORKTREE_CHECKPOINT {
            return Err(DefinitionError::InvalidField(format!(
                "checkpoint name {name} is reserved"
            )));
        }
        if !names.insert(name.clone()) {
            return Err(DefinitionError::DuplicateCheckpoint(name.clone()));
        }
        let git = &checkpoint.git;
        if git.is_empty()
            || git.len() > 256
            || git.starts_with('-')
            || git
                .chars()
                .any(|character| character.is_control() || character.is_whitespace())
        {
            return Err(DefinitionError::InvalidField(format!(
                "invalid Git reference {git:?} for checkpoint {name}"
            )));
        }
    }
    Ok(())
}

/**
 * FNV-1a hash used for stable, non-cryptographic fingerprints.
 */
pub fn fnv1a(bytes: &[u8]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for byte in bytes {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

/**
 * Discovered definition and its repository-relative display path.
 */
#[derive(Clone, Debug, PartialEq)]
pub struct DiscoveredDefinition {
    pub definition: BenchmarkDefinition,
    pub display_path: String,
    pub digest: String,
}

impl DiscoveredDefinition {
    /**
     * Attach a repository-relative display path and content digest.
     */
    pub fn new(repository: &Path, definition: BenchmarkDefinition) -> Self {
        let display_path = definition
            .path
            .strip_prefix(repository)
            .unwrap_or(&definition.path)
            .to_string_lossy()
            .replace('\\', "/");
        let digest = format!(
            "{:016x}",
            fnv1a(display_path.as_bytes()) ^ fnv1a(definition.fingerprint.as_bytes())
        );
        Self {
            definition,
            display_path,
            digest,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EXAMPLE: &str = r#"
schema = 1
title = "Three-axis trapezoidal interpolation"
description = """
Measures steady-state interpolation latency for a three-axis linear movement.
"""
workload_id = "execution.steady"
workload_version = 1

[parameters]
axis_count = 3
profile = "trapezoidal"
phase = "cruise"

[measurement]
warmup_operations = 100
iterations = 1000
repetitions = 3
logical_tick_ns = 1000000
execution_budget_ns = 250000

[[checkpoints]]
name = "initial"
git = "abc1234"
annotation = "first implementation"
comment = """
Initial profiled movement.
"""

[[checkpoints]]
name = "profiles"
git = "def5678"
"#;

    #[test]
    fn parses_definition_parameters_measurement_and_checkpoints() {
        let definition =
            BenchmarkDefinition::parse("testing/benchmarks/execution/linear.bldb", EXAMPLE)
                .expect("definition");
        assert_eq!(definition.workload_id, "execution.steady");
        assert_eq!(definition.parameters.integer("axis_count"), Some(3));
        assert_eq!(definition.parameters.text("phase"), Some("cruise"));
        assert_eq!(definition.measurement.iterations, Some(1000));
        assert_eq!(definition.checkpoints.len(), 2);
        assert_eq!(definition.checkpoints[0].name, "initial");
        assert!(definition.checkpoints[0].comment.is_some());
    }

    #[test]
    fn appends_head_automatically_and_preserves_order() {
        let definition = BenchmarkDefinition::parse("bench.bldb", EXAMPLE).expect("definition");
        let checkpoints = definition.checkpoints_with_head();
        assert_eq!(
            checkpoints
                .iter()
                .map(|checkpoint| checkpoint.name.as_str())
                .collect::<Vec<_>>(),
            vec!["initial", "profiles", "HEAD"]
        );
    }

    #[test]
    fn rejects_duplicate_and_reserved_checkpoint_names() {
        let duplicate = EXAMPLE.replace("name = \"profiles\"", "name = \"initial\"");
        assert!(matches!(
            BenchmarkDefinition::parse("bench.bldb", &duplicate),
            Err(DefinitionError::DuplicateCheckpoint(_))
        ));
        let reserved = EXAMPLE.replace("name = \"profiles\"", "name = \"HEAD\"");
        assert!(BenchmarkDefinition::parse("bench.bldb", &reserved).is_err());
    }

    #[test]
    fn rejects_unsafe_git_references() {
        let injected = EXAMPLE.replace("git = \"def5678\"", "git = \"--upload-pack=evil\"");
        assert!(BenchmarkDefinition::parse("bench.bldb", &injected).is_err());
    }

    #[test]
    fn resolves_overrides_over_profile_defaults() {
        let definition = BenchmarkDefinition::parse("bench.bldb", EXAMPLE).expect("definition");
        let mut config = BenchmarkConfig::for_profile(crate::config::Profile::Standard);
        config.iterations = 50;
        let resolved = definition.measurement.resolve(&config).expect("resolved");
        assert_eq!(resolved.settings.iterations, 1000);
        assert_eq!(resolved.settings.logical_tick_ns, 1_000_000);
        assert_eq!(resolved.modes, config.modes);
    }
}
