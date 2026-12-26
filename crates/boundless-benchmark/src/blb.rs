//! Declarative `.blb` (Boundless Benchmark) definitions and discovery.
//!
//! The syntax is modeled on Eck's `.eckb` format:
//!
//! ```text
//! # Human-readable title
//! Description of the measured workload.
//!
//! >>> checkpoint initial <git-reference>
//! Description of this revision's change.
//!
//! >>> parameter leaf_count 10000
//! >>> setting timeout_ms 600000
//! ```
//!
//! The benchmark identifier, crate, target name, Rust source path, and log
//! directory are derived from `crates/<crate>/benches/performance/<name>/<name>.blb`
//! rather than duplicated in the document. `HEAD` is appended automatically.

use std::collections::BTreeSet;
use std::fs;
use std::path::{Component, Path, PathBuf};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::config::BenchmarkConfig;
use crate::metadata::fnv1a;
use crate::metric::MetricMode;
use crate::settings::{BenchmarkParameters, ParameterValue, WorkloadSettings};

/// Default performance benchmark directory below each crate.
pub const PERFORMANCE_BENCH_ROOT: &str = "benches/performance";
/// Reserved automatic checkpoint name.
pub const HEAD_CHECKPOINT: &str = "HEAD";
/// Reserved working-tree checkpoint name.
pub const WORKTREE_CHECKPOINT: &str = "WORKTREE";

/// One named historical checkpoint in a `.blb` file.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BlbCheckpoint {
    /// Unique checkpoint label within this definition; HEAD and WORKTREE are reserved.
    pub name: String,
    /// Git reference to resolve when building this checkpoint.
    pub git: String,
    /// Optional explanation collected from the checkpoint directive and following lines.
    pub description: Option<String>,
}

/// Optional measurement configuration declared in a `.blb` file.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BlbMeasurement {
    /// Override for the number of unmeasured operations per repetition.
    pub warmup_operations: Option<u64>,
    /// Override for the number of measured operations per repetition.
    pub iterations: Option<u64>,
    /// Override for the number of measurement repetitions.
    pub repetitions: Option<u32>,
    /// Override for the number of operations grouped into a batch.
    pub batch_size: Option<u64>,
    /// Override for the deterministic workload generation seed.
    pub seed: Option<u64>,
    /// Optional per-worker timeout in milliseconds.
    pub timeout_ms: Option<u64>,
    /// Optional maximum number of adaptive timing samples.
    pub max_samples: Option<u32>,
    /// Optional adaptive timing sample acquisition budget in milliseconds.
    pub sampling_budget_ms: Option<u64>,
    /// Optional relative standard error target for adaptive timing sampling.
    pub relative_sample_error: Option<f64>,
    /// Optional list of measurement modes to run for this definition.
    pub modes: Option<Vec<MetricMode>>,
}

impl BlbMeasurement {
    /// Reject zero counts and duplicate modes.
    pub fn validate(&self) -> Result<(), BlbError> {
        for (name, value) in [
            ("warmup_operations", self.warmup_operations),
            ("iterations", self.iterations),
            ("repetitions", self.repetitions.map(u64::from)),
            ("batch_size", self.batch_size),
            ("timeout_ms", self.timeout_ms),
            ("max_samples", self.max_samples.map(u64::from)),
            ("sampling_budget_ms", self.sampling_budget_ms),
        ] {
            if let Some(value) = value
                && value == 0
            {
                return Err(BlbError::InvalidField(format!(
                    "{name} must be greater than zero"
                )));
            }
        }
        if let Some(modes) = &self.modes {
            if modes.is_empty() {
                return Err(BlbError::InvalidField(
                    "modes must contain at least one mode".to_owned(),
                ));
            }
            let mut unique = BTreeSet::new();
            for mode in modes {
                if !unique.insert(*mode) {
                    return Err(BlbError::InvalidField(format!(
                        "measurement mode {} is repeated",
                        mode.as_str()
                    )));
                }
            }
        }
        if let Some(value) = self.relative_sample_error
            && (!value.is_finite() || value <= 0.0 || value >= 1.0)
        {
            return Err(BlbError::InvalidField(format!(
                "relative_sample_error must be in (0, 1), got {value}"
            )));
        }
        Ok(())
    }

    /// Resolve effective settings using explicit CLI values, then `.blb`
    /// overrides, then profile defaults.
    pub fn resolve_settings(&self, config: &BenchmarkConfig) -> WorkloadSettings {
        WorkloadSettings {
            logical_tick_ns: choose(config, "logical_tick_ns", None, config.logical_tick_ns),
            execution_budget_ns: choose(
                config,
                "execution_budget_ns",
                None,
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
                None,
                config.max_workload_duration_ns,
            ),
            max_samples: choose(config, "max_samples", self.max_samples, config.max_samples),
            sampling_budget_ns: choose(
                config,
                "sampling_budget_ns",
                self.sampling_budget_ms
                    .map(|value| value.saturating_mul(1_000_000)),
                config.sampling_budget_ns,
            ),
            relative_sample_error: choose(
                config,
                "relative_sample_error",
                self.relative_sample_error,
                config.relative_sample_error,
            ),
        }
    }
}

fn choose<T: Copy>(config: &BenchmarkConfig, key: &str, definition: Option<T>, profile: T) -> T {
    if config.is_explicit(key) {
        profile
    } else {
        definition.unwrap_or(profile)
    }
}

/// One parsed, validated `.blb` benchmark definition.
#[derive(Clone, Debug, PartialEq)]
pub struct BlbDefinition {
    /// Filesystem path of the definition as supplied or discovered.
    pub path: PathBuf,
    /// Normalized path used in reports, relative to the repository when possible.
    pub display_path: String,
    /// Crate name derived from the definition's directory layout.
    pub crate_name: String,
    /// Benchmark name derived from the containing directory and file name.
    pub benchmark_name: String,
    /// Stable identity `<crate>:<benchmark>`.
    pub benchmark_id: String,
    /// Positive workload version used to distinguish incompatible definitions.
    pub benchmark_version: u32,
    /// Human readable title from the first line of the definition.
    pub title: String,
    /// Workload description preceding the first directive.
    pub description: String,
    /// Path to the Rust implementation beside the definition.
    pub implementation_path: PathBuf,
    /// Name used for the benchmark build target.
    pub target_name: String,
    /// Directory beside the definition where benchmark logs are stored.
    pub logs_dir: PathBuf,
    /// Cargo features requested on the subject in the isolated benchmark harness.
    pub subject_features: Vec<String>,
    /// Named, typed inputs supplied to the workload.
    pub parameters: BenchmarkParameters,
    /// Definition level measurement overrides, before CLI and profile resolution.
    pub measurement: BlbMeasurement,
    /// Declared historical checkpoints in source order, excluding automatic HEAD.
    pub checkpoints: Vec<BlbCheckpoint>,
    /// Hexadecimal FNV-1a hash of the definition text after CRLF normalization.
    pub fingerprint: String,
}

impl BlbDefinition {
    /// Parse a definition using its path to derive the benchmark identity and companion paths.
    /// Reject malformed directives, invalid settings and unsupported directory layouts.
    pub fn parse(path: impl Into<PathBuf>, text: &str) -> Result<Self, BlbError> {
        let path = path.into();
        let (crate_name, benchmark_name) = derive_layout(&path)?;
        let normalized = text.replace("\r\n", "\n");
        let mut lines = normalized.lines();
        let first = lines.next().ok_or(BlbError::MissingTitle)?;
        let title = first
            .strip_prefix("# ")
            .ok_or(BlbError::MissingTitle)?
            .trim();
        if title.is_empty() {
            return Err(BlbError::MissingTitle);
        }

        let mut description_lines = Vec::new();
        let mut checkpoints: Vec<BlbCheckpoint> = Vec::new();
        let mut subject_features = Vec::new();
        let mut parameters = BenchmarkParameters::new();
        let mut measurement = BlbMeasurement::default();
        let mut benchmark_version = 1_u32;
        #[derive(Clone, Copy)]
        enum Section {
            Description,
            Checkpoint(usize),
            Other,
        }
        let mut section = Section::Description;

        for (offset, raw_line) in lines.enumerate() {
            let line_number = offset + 2;
            let trimmed = raw_line.trim();
            if trimmed.starts_with(">>>") {
                let directive = trimmed.trim_start_matches('>').trim();
                let (keyword, rest) = split_token(directive);
                match keyword {
                    "checkpoint" => {
                        let (name, rest) = split_token(rest);
                        let (git, inline) = split_token(rest);
                        validate_checkpoint_name(name, line_number)?;
                        validate_git_reference(git, line_number)?;
                        if checkpoints.iter().any(|checkpoint| checkpoint.name == name) {
                            return Err(BlbError::DuplicateCheckpoint {
                                line: line_number,
                                name: name.to_owned(),
                            });
                        }
                        let description =
                            (!inline.trim().is_empty()).then(|| inline.trim().to_owned());
                        checkpoints.push(BlbCheckpoint {
                            name: name.to_owned(),
                            git: git.to_owned(),
                            description,
                        });
                        section = Section::Checkpoint(checkpoints.len() - 1);
                    }
                    "feature" => {
                        let name = rest.trim();
                        if !valid_identifier(name)
                            || subject_features.iter().any(|existing| existing == name)
                        {
                            return Err(BlbError::Syntax {
                                line: line_number,
                                message: "expected one unique subject feature name".into(),
                            });
                        }
                        subject_features.push(name.to_owned());
                        section = Section::Other;
                    }
                    "parameter" => {
                        let (name, rest) = split_token(rest);
                        if name.is_empty() || rest.trim().is_empty() {
                            return Err(BlbError::Syntax {
                                line: line_number,
                                message: "expected '>>> parameter <name> <toml-value>'".to_owned(),
                            });
                        }
                        let value =
                            parse_parameter_value(name, rest.trim()).map_err(|message| {
                                BlbError::Syntax {
                                    line: line_number,
                                    message,
                                }
                            })?;
                        if parameters.get(name).is_some() {
                            return Err(BlbError::DuplicateParameter {
                                line: line_number,
                                name: name.to_owned(),
                            });
                        }
                        parameters.insert(name, value);
                        section = Section::Other;
                    }
                    "setting" => {
                        let (name, rest) = split_token(rest);
                        if name.is_empty() || rest.trim().is_empty() {
                            return Err(BlbError::Syntax {
                                line: line_number,
                                message: "expected '>>> setting <name> <value>'".to_owned(),
                            });
                        }
                        apply_setting(name, rest.trim(), &mut measurement, line_number)?;
                        section = Section::Other;
                    }
                    "version" => {
                        if rest.trim().is_empty() || rest.split_whitespace().count() != 1 {
                            return Err(BlbError::Syntax {
                                line: line_number,
                                message: "expected '>>> version <positive-integer>'".to_owned(),
                            });
                        }
                        benchmark_version = rest
                            .trim()
                            .parse::<u32>()
                            .ok()
                            .filter(|value| *value > 0)
                            .ok_or_else(|| BlbError::Syntax {
                                line: line_number,
                                message: "benchmark version must be a positive integer".to_owned(),
                            })?;
                        section = Section::Other;
                    }
                    other => {
                        return Err(BlbError::UnknownDirective {
                            line: line_number,
                            directive: other.to_owned(),
                        });
                    }
                }
                continue;
            }
            match section {
                Section::Description => description_lines.push(raw_line.to_owned()),
                Section::Checkpoint(index) => {
                    if trimmed.is_empty() {
                        if let Some(existing) = checkpoints[index].description.as_mut() {
                            existing.push('\n');
                        }
                    } else if let Some(description) = checkpoints[index].description.as_mut() {
                        description.push('\n');
                        description.push_str(raw_line);
                    } else {
                        checkpoints[index].description = Some(raw_line.to_owned());
                    }
                }
                Section::Other => {
                    if !trimmed.is_empty() && !trimmed.starts_with('#') {
                        return Err(BlbError::Syntax {
                            line: line_number,
                            message: "unexpected text after parameter or setting; place benchmark description before directives".to_owned(),
                        });
                    }
                }
            }
        }

        let description = trim_multiline(&description_lines);
        if description.is_empty() {
            return Err(BlbError::MissingDescription);
        }
        for checkpoint in &mut checkpoints {
            if let Some(checkpoint_description) = checkpoint.description.take() {
                let trimmed = checkpoint_description.trim();
                if !trimmed.is_empty() {
                    checkpoint.description = Some(trimmed.to_owned());
                }
            }
        }
        parameters
            .validate()
            .map_err(|error| BlbError::InvalidField(error.to_string()))?;
        measurement.validate()?;
        let benchmark_id = format!("{crate_name}:{benchmark_name}");
        let parent = path.parent().unwrap_or_else(|| Path::new("."));
        let implementation_path = parent.join(format!("{benchmark_name}.rs"));
        let logs_dir = parent.join("logs");
        let display_path = path.to_string_lossy().replace('\\', "/");
        let fingerprint = format!("{:016x}", fnv1a(normalized.as_bytes()));
        Ok(Self {
            path,
            display_path,
            crate_name,
            benchmark_name: benchmark_name.clone(),
            benchmark_id,
            benchmark_version,
            title: title.to_owned(),
            description,
            implementation_path,
            target_name: benchmark_name,
            logs_dir,
            subject_features,
            parameters,
            measurement,
            checkpoints,
            fingerprint,
        })
    }

    /// Attach a repository-relative display path after discovery.
    pub fn with_repository(mut self, repository_root: &Path) -> Self {
        self.display_path = self
            .path
            .strip_prefix(repository_root)
            .unwrap_or(&self.path)
            .to_string_lossy()
            .replace('\\', "/");
        self
    }

    /// Return declared checkpoints in order, appending the committed HEAD if absent.
    pub fn checkpoints_with_head(&self) -> Vec<BlbCheckpoint> {
        let mut checkpoints = self.checkpoints.clone();
        if !checkpoints
            .iter()
            .any(|checkpoint| checkpoint.name == HEAD_CHECKPOINT)
        {
            checkpoints.push(BlbCheckpoint {
                name: HEAD_CHECKPOINT.to_owned(),
                git: HEAD_CHECKPOINT.to_owned(),
                description: Some("current committed revision".to_owned()),
            });
        }
        checkpoints
    }

    /// Read the benchmark implementation source for fingerprinting and build
    /// injection.
    pub fn implementation_source(&self) -> Result<String, BlbError> {
        fs::read_to_string(&self.implementation_path).map_err(|error| {
            BlbError::ReadImplementation {
                path: self.implementation_path.clone(),
                message: error.to_string(),
            }
        })
    }

    /// Return the complete implementation fingerprint (definition plus Rust
    /// source plus toolkit/methodology version).
    pub fn implementation_fingerprint(&self) -> Result<String, BlbError> {
        let source = self.implementation_source()?;
        let material = format!(
            "blb={};benchmark={};version={};toolkit={};methodology={};source={}",
            self.fingerprint,
            self.benchmark_id,
            self.benchmark_version,
            env!("CARGO_PKG_VERSION"),
            crate::external::MEASUREMENT_METHODOLOGY_VERSION,
            source
        );
        Ok(format!("{:016x}", fnv1a(material.as_bytes())))
    }

    /// Return a fingerprint of the workload definition and implementation
    /// source that is independent of the toolkit version and methodology.
    pub fn workload_fingerprint(&self) -> Result<String, BlbError> {
        let source = self.implementation_source()?;
        let material = format!(
            "blb={};benchmark={};version={};source={}",
            self.fingerprint, self.benchmark_id, self.benchmark_version, source
        );
        Ok(format!("{:016x}", fnv1a(material.as_bytes())))
    }
}

/// Discover `.blb` definitions from explicit files/directories or from every
/// crate's `benches/performance/` directory.
pub fn discover(
    roots: &[PathBuf],
    repository_root: &Path,
) -> Result<Vec<BlbDefinition>, BlbDiscoveryError> {
    let roots = if roots.is_empty() {
        vec![repository_root.join("crates")]
    } else {
        roots.to_vec()
    };
    let mut paths = BTreeSet::new();
    for root in &roots {
        collect_paths(root, &mut paths)?;
    }
    if paths.is_empty() {
        return Err(BlbDiscoveryError::NoBenchmarks);
    }
    let mut definitions = Vec::with_capacity(paths.len());
    let mut identities = BTreeSet::new();
    for path in paths {
        let text = fs::read_to_string(&path).map_err(|error| BlbDiscoveryError::Read {
            path: path.clone(),
            message: error.to_string(),
        })?;
        let definition =
            BlbDefinition::parse(&path, &text).map_err(|error| BlbDiscoveryError::Invalid {
                path: path.clone(),
                message: error.to_string(),
            })?;
        if !identities.insert(definition.benchmark_id.clone()) {
            return Err(BlbDiscoveryError::DuplicateBenchmark {
                path,
                benchmark_id: definition.benchmark_id,
            });
        }
        definitions.push(definition.with_repository(repository_root));
    }
    Ok(definitions)
}

fn collect_paths(path: &Path, paths: &mut BTreeSet<PathBuf>) -> Result<(), BlbDiscoveryError> {
    let metadata = fs::symlink_metadata(path).map_err(|error| BlbDiscoveryError::Read {
        path: path.to_path_buf(),
        message: error.to_string(),
    })?;
    if metadata.file_type().is_symlink() {
        return Err(BlbDiscoveryError::UnsupportedPath(path.to_path_buf()));
    }
    if metadata.is_file() {
        if path.extension().is_some_and(|extension| extension == "blb") {
            paths.insert(path.to_path_buf());
            return Ok(());
        }
        return Err(BlbDiscoveryError::UnsupportedPath(path.to_path_buf()));
    }
    if !metadata.is_dir() {
        return Err(BlbDiscoveryError::UnsupportedPath(path.to_path_buf()));
    }
    let mut entries: Vec<_> = fs::read_dir(path)
        .map_err(|error| BlbDiscoveryError::Read {
            path: path.to_path_buf(),
            message: error.to_string(),
        })?
        .collect::<Result<_, _>>()
        .map_err(|error| BlbDiscoveryError::Read {
            path: path.to_path_buf(),
            message: error.to_string(),
        })?;
    entries.sort_by_key(|entry| entry.path());
    for entry in entries {
        let entry_path = entry.path();
        let file_type = entry.file_type().map_err(|error| BlbDiscoveryError::Read {
            path: entry_path.clone(),
            message: error.to_string(),
        })?;
        if file_type.is_dir() {
            let name = entry.file_name();
            if name == ".git" || name == "target" || name == "node_modules" || name == "logs" {
                continue;
            }
            collect_paths(&entry_path, paths)?;
        } else if file_type.is_file()
            && entry_path
                .extension()
                .is_some_and(|extension| extension == "blb")
        {
            paths.insert(entry_path);
        }
    }
    Ok(())
}

fn derive_layout(path: &Path) -> Result<(String, String), BlbError> {
    let components: Vec<String> = path
        .components()
        .filter_map(|component| match component {
            Component::Normal(value) => Some(value.to_string_lossy().into_owned()),
            _ => None,
        })
        .collect();
    let crates_index = components
        .iter()
        .rposition(|value| value == "crates")
        .ok_or_else(|| BlbError::InvalidLayout(path.to_path_buf()))?;
    let suffix = &components[crates_index..];
    if suffix.len() != 6 || suffix[2] != "benches" || suffix[3] != "performance" {
        return Err(BlbError::InvalidLayout(path.to_path_buf()));
    }
    let crate_name = &suffix[1];
    let benchmark_name = &suffix[4];
    let file_name = &suffix[5];
    if file_name != &format!("{benchmark_name}.blb")
        || !valid_identifier(crate_name)
        || !valid_identifier(benchmark_name)
    {
        return Err(BlbError::InvalidLayout(path.to_path_buf()));
    }
    Ok((crate_name.clone(), benchmark_name.clone()))
}

fn validate_checkpoint_name(name: &str, line: usize) -> Result<(), BlbError> {
    if name.is_empty()
        || name.len() > 64
        || !name
            .chars()
            .all(|character| character.is_ascii_alphanumeric() || "._-".contains(character))
    {
        return Err(BlbError::Syntax {
            line,
            message: format!("invalid checkpoint name {name:?}"),
        });
    }
    if name == HEAD_CHECKPOINT || name == WORKTREE_CHECKPOINT {
        return Err(BlbError::Syntax {
            line,
            message: format!("checkpoint name {name} is reserved"),
        });
    }
    Ok(())
}

fn validate_git_reference(reference: &str, line: usize) -> Result<(), BlbError> {
    if reference.is_empty()
        || reference.len() > 256
        || reference.starts_with('-')
        || reference
            .chars()
            .any(|character| character.is_control() || character.is_whitespace())
    {
        return Err(BlbError::Syntax {
            line,
            message: format!("invalid Git reference {reference:?}"),
        });
    }
    Ok(())
}

fn parse_parameter_value(name: &str, raw: &str) -> Result<ParameterValue, String> {
    let document = format!("value = {raw}");
    let table: toml::Table = toml::from_str(&document)
        .map_err(|error| format!("invalid TOML value for parameter {name}: {error}"))?;
    match table.get("value").cloned() {
        Some(toml::Value::Integer(value)) => Ok(ParameterValue::Integer(value)),
        Some(toml::Value::Float(value)) => Ok(ParameterValue::Float(value)),
        Some(toml::Value::Boolean(value)) => Ok(ParameterValue::Bool(value)),
        Some(toml::Value::String(value)) => Ok(ParameterValue::Text(value)),
        _ => Err(format!("parameter {name} must be a TOML scalar")),
    }
}

fn apply_setting(
    name: &str,
    raw: &str,
    measurement: &mut BlbMeasurement,
    line: usize,
) -> Result<(), BlbError> {
    let parse_u64 = || {
        raw.parse::<u64>().map_err(|_| BlbError::Syntax {
            line,
            message: format!("setting {name} requires a positive integer"),
        })
    };
    match name {
        "warmup_operations" => measurement.warmup_operations = Some(parse_u64()?),
        "iterations" => measurement.iterations = Some(parse_u64()?),
        "repetitions" => {
            let value = parse_u64()?;
            let value = u32::try_from(value).map_err(|_| BlbError::Syntax {
                line,
                message: "repetitions is too large".to_owned(),
            })?;
            measurement.repetitions = Some(value);
        }
        "batch_size" => measurement.batch_size = Some(parse_u64()?),
        "seed" => measurement.seed = Some(parse_u64()?),
        "timeout_ms" => measurement.timeout_ms = Some(parse_u64()?),
        "max_samples" => {
            let value = parse_u64()?;
            measurement.max_samples = Some(u32::try_from(value).map_err(|_| BlbError::Syntax {
                line,
                message: "max_samples is too large".to_owned(),
            })?);
        }
        "sampling_budget_ms" => measurement.sampling_budget_ms = Some(parse_u64()?),
        "relative_sample_error" => {
            let value = raw.parse::<f64>().map_err(|_| BlbError::Syntax {
                line,
                message: "setting relative_sample_error requires a decimal fraction".to_owned(),
            })?;
            measurement.relative_sample_error = Some(value);
        }
        "modes" => {
            let mut modes = Vec::new();
            for token in raw.split(',').map(str::trim) {
                let mode = MetricMode::parse(token).ok_or_else(|| BlbError::Syntax {
                    line,
                    message: format!("unknown measurement mode {token:?}"),
                })?;
                modes.push(mode);
            }
            measurement.modes = Some(modes);
        }
        other => {
            return Err(BlbError::UnknownSetting {
                line,
                setting: other.to_owned(),
            });
        }
    }
    Ok(())
}

fn trim_multiline(lines: &[String]) -> String {
    let mut start = 0;
    let mut end = lines.len();
    while start < end && lines[start].trim().is_empty() {
        start += 1;
    }
    while end > start && lines[end - 1].trim().is_empty() {
        end -= 1;
    }
    lines[start..end]
        .iter()
        .map(|line| line.trim_end())
        .collect::<Vec<_>>()
        .join("\n")
}

fn split_token(value: &str) -> (&str, &str) {
    let trimmed = value.trim_start();
    match trimmed.find(char::is_whitespace) {
        Some(index) => (&trimmed[..index], trimmed[index..].trim_start()),
        None => (trimmed, ""),
    }
}

fn valid_identifier(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= 128
        && value.chars().all(|character| {
            character.is_ascii_lowercase() || character.is_ascii_digit() || "_-".contains(character)
        })
}

/// Parse failure for one `.blb` definition.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum BlbError {
    #[error("benchmark definition must start with '# <title>'")]
    /// The first line did not contain a nonempty title prefixed by #.
    MissingTitle,
    #[error("benchmark definition requires a nonempty description before its first directive")]
    /// No workload description appeared before the directives.
    MissingDescription,
    #[error(
        "invalid .blb layout; expected crates/<crate>/benches/performance/<name>/<name>.blb: {0}"
    )]
    /// The path does not match the required crate and benchmark layout.
    InvalidLayout(PathBuf),
    #[error("line {line}: {message}")]
    /// A directive or text section is malformed at the reported line.
    Syntax {
        /// One-based source line where parsing failed.
        line: usize,
        /// Explanation of the syntax problem.
        message: String,
    },
    #[error("line {line}: unknown directive {directive:?}")]
    /// A directive name is not supported by the parser.
    UnknownDirective {
        /// One-based source line containing the directive.
        line: usize,
        /// Unrecognized directive name.
        directive: String,
    },
    #[error("line {line}: unknown setting {setting:?}")]
    /// A measurement setting name is not recognized.
    UnknownSetting {
        /// One-based source line containing the setting.
        line: usize,
        /// Unrecognized measurement setting name.
        setting: String,
    },
    #[error("line {line}: duplicate checkpoint name {name:?}")]
    /// A checkpoint label was declared more than once.
    DuplicateCheckpoint {
        /// One-based source line of the repeated declaration.
        line: usize,
        /// Checkpoint label already declared.
        name: String,
    },
    #[error("line {line}: duplicate parameter {name:?}")]
    /// A workload parameter name was declared more than once.
    DuplicateParameter {
        /// One-based source line of the repeated declaration.
        line: usize,
        /// Parameter name already declared.
        name: String,
    },
    #[error("invalid benchmark definition field: {0}")]
    /// A parsed parameter or measurement setting failed validation.
    InvalidField(String),
    #[error("cannot read benchmark implementation {path}: {message}")]
    /// The companion Rust source could not be read.
    ReadImplementation {
        /// Path to the Rust implementation that could not be read.
        path: PathBuf,
        /// Operating system error description.
        message: String,
    },
}

/// Failure discovering or parsing `.blb` benchmark definitions.
#[derive(Debug, Error)]
pub enum BlbDiscoveryError {
    #[error("no .blb benchmark definitions were found")]
    /// No definition files were found in the requested roots.
    NoBenchmarks,
    #[error("cannot read {path}: {message}")]
    /// A discovery root or definition could not be inspected or read.
    Read {
        /// Path that could not be inspected or read.
        path: PathBuf,
        /// Operating system error description.
        message: String,
    },
    #[error("invalid benchmark definition {path}: {message}")]
    /// A discovered definition failed to parse or validate.
    Invalid {
        /// Path to the rejected definition.
        path: PathBuf,
        /// Parser or validation diagnostic.
        message: String,
    },
    #[error("duplicate benchmark identity {benchmark_id} in {path}")]
    /// Multiple definitions share a crate and benchmark identity.
    DuplicateBenchmark {
        /// Path to the conflicting definition.
        path: PathBuf,
        /// Repeated crate and benchmark identity.
        benchmark_id: String,
    },
    #[error("benchmark path must be a .blb file or directory: {0}")]
    /// A requested path is not a supported directory or .blb file.
    UnsupportedPath(PathBuf),
}

#[cfg(test)]
mod tests {
    use super::*;

    const VALID: &str = r#"# State memory allocation performance

Measures allocation behavior of the state subsystem.

>>> checkpoint initial-implementation 0123456789abcdef0123456789abcdef01234567
Initial implementation of the benchmark.

>>> checkpoint allocation-optimization abcdef0123456789abcdef0123456789abcdef01
Reduced temporary allocations during state access.
>>> parameter leaf_count 10000
>>> setting repetitions 5
>>> setting modes allocations,memory
>>> version 2
"#;

    const PATH: &str = "crates/boundless-state/benches/performance/memory/memory.blb";

    #[test]
    fn features_are_explicit_validated_and_fingerprinted() {
        let baseline = BlbDefinition::parse(PATH, VALID).unwrap();
        assert!(baseline.subject_features.is_empty());
        let enabled = format!("{VALID}>>> feature process-timing\n");
        let definition = BlbDefinition::parse(PATH, &enabled).unwrap();
        assert_eq!(definition.subject_features, ["process-timing"]);
        assert_ne!(baseline.fingerprint, definition.fingerprint);
        for invalid in ["process-timing", "a b", "x/y", "", "x\""] {
            assert!(
                BlbDefinition::parse(PATH, &format!("{enabled}>>> feature {invalid}")).is_err()
            );
        }
    }

    #[test]
    fn parses_title_description_checkpoints_parameters_and_settings() {
        let definition = BlbDefinition::parse(PATH, VALID).expect("definition");
        assert_eq!(definition.title, "State memory allocation performance");
        assert_eq!(
            definition.description,
            "Measures allocation behavior of the state subsystem."
        );
        assert_eq!(definition.benchmark_id, "boundless-state:memory");
        assert_eq!(definition.benchmark_version, 2);
        assert_eq!(definition.target_name, "memory");
        assert_eq!(definition.parameters.integer("leaf_count"), Some(10_000));
        assert_eq!(definition.measurement.repetitions, Some(5));
        assert_eq!(
            definition.measurement.modes,
            Some(vec![MetricMode::Allocations, MetricMode::Memory])
        );
        assert_eq!(definition.checkpoints.len(), 2);
        assert_eq!(definition.checkpoints[0].name, "initial-implementation");
        assert!(
            definition.checkpoints[0]
                .description
                .as_deref()
                .expect("description")
                .contains("Initial implementation")
        );
        assert_eq!(definition.checkpoints[1].name, "allocation-optimization");
    }

    #[test]
    fn appends_head_and_preserves_declared_order() {
        let definition = BlbDefinition::parse(PATH, VALID).expect("definition");
        let names: Vec<_> = definition
            .checkpoints_with_head()
            .into_iter()
            .map(|checkpoint| checkpoint.name)
            .collect();
        assert_eq!(
            names,
            vec!["initial-implementation", "allocation-optimization", "HEAD"]
        );
    }

    #[test]
    fn rejects_duplicate_checkpoints_and_reserved_names() {
        let duplicate = VALID.replace("allocation-optimization", "initial-implementation");
        assert!(matches!(
            BlbDefinition::parse(PATH, &duplicate),
            Err(BlbError::DuplicateCheckpoint { .. })
        ));
        let reserved = VALID.replace("initial-implementation", "HEAD");
        assert!(matches!(
            BlbDefinition::parse(PATH, &reserved),
            Err(BlbError::Syntax { .. })
        ));
    }

    #[test]
    fn rejects_invalid_directives_references_and_layouts() {
        let unknown = format!("{VALID}\n>>> mystery value\n");
        assert!(matches!(
            BlbDefinition::parse(PATH, &unknown),
            Err(BlbError::UnknownDirective { .. })
        ));
        let unsafe_ref = VALID.replace(
            "abcdef0123456789abcdef0123456789abcdef01",
            "--upload-pack=evil",
        );
        assert!(matches!(
            BlbDefinition::parse(PATH, &unsafe_ref),
            Err(BlbError::Syntax { .. })
        ));
        assert!(matches!(
            BlbDefinition::parse("benchmarks/memory.blb", VALID),
            Err(BlbError::InvalidLayout(_))
        ));
        let wrong_name = BlbDefinition::parse(
            "crates/boundless-state/benches/performance/memory/other.blb",
            VALID,
        );
        assert!(matches!(wrong_name, Err(BlbError::InvalidLayout(_))));
    }

    #[test]
    fn rejects_missing_description_and_duplicate_parameters() {
        let missing = "# Title\n>>> checkpoint a abcdef\n";
        assert!(matches!(
            BlbDefinition::parse(PATH, missing),
            Err(BlbError::MissingDescription)
        ));
        let duplicate = format!("{VALID}\n>>> parameter leaf_count 12\n");
        assert!(matches!(
            BlbDefinition::parse(PATH, &duplicate),
            Err(BlbError::DuplicateParameter { .. })
        ));
    }

    #[test]
    fn discovers_definitions_under_crate_performance_layouts() {
        let directory = tempfile::tempdir().expect("tempdir");
        let root = directory.path();
        let bench_dir = root.join("crates/example/benches/performance/memory");
        fs::create_dir_all(&bench_dir).expect("directory");
        fs::write(bench_dir.join("memory.blb"), VALID).expect("blb");
        fs::write(bench_dir.join("memory.rs"), "fn main() {}\n").expect("rust");
        let definitions = discover(&[], root).expect("discovery");
        assert_eq!(definitions.len(), 1);
        assert_eq!(
            definitions[0].display_path,
            "crates/example/benches/performance/memory/memory.blb"
        );
        assert_eq!(
            definitions[0].implementation_path,
            bench_dir.join("memory.rs")
        );
        assert_eq!(definitions[0].logs_dir, bench_dir.join("logs"));
    }
}
