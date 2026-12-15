//! Per-benchmark historical logs: collision-safe persistence and baseline
//! discovery. Invalid `.invalid` artifacts never become automatic baselines.

use std::collections::BTreeMap;
use std::fs::{self, OpenOptions};
use std::io::Write as _;
use std::path::{Path, PathBuf};

use serde::Serialize;
use thiserror::Error;

use crate::blb::BlbDefinition;
use crate::config::BenchmarkConfig;
use crate::environment::Environment;
use crate::external::MEASUREMENT_METHODOLOGY_VERSION;
use crate::metadata::BuildMetadata;
use crate::metric::MetricMode;
use crate::report::{BenchmarkReport, REPORT_SCHEMA_VERSION, build_compatibility_issue};

/// Paths created for one persisted Markdown/JSON report pair.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct WrittenReport {
    /// Shared filename stem of the saved report pair.
    pub base_name: String,
    /// Path to the generated Markdown report.
    pub markdown: PathBuf,
    /// Path to the structured JSON report.
    pub json: PathBuf,
    /// Whether the report was marked invalid for official history.
    pub invalid: bool,
}

/// Persist a validated report pair without ever overwriting an existing file.
pub fn write_report_pair(
    report: &BenchmarkReport,
    logs_dir: &Path,
) -> Result<WrittenReport, HistoryError> {
    report
        .validate()
        .map_err(|error| HistoryError::InvalidReport(error.to_string()))?;
    fs::create_dir_all(logs_dir)?;
    let markdown = report.render_markdown();
    let json = report
        .to_json_pretty()
        .map_err(|error| HistoryError::InvalidReport(error.to_string()))?;
    let base = report.file_base_name();
    for attempt in 0..10_000_u32 {
        let candidate = if attempt == 0 {
            base.clone()
        } else if let Some(stem) = base.strip_suffix(".invalid") {
            format!("{stem}-{attempt:02}.invalid")
        } else {
            format!("{base}-{attempt:02}")
        };
        let markdown_path = logs_dir.join(format!("{candidate}.md"));
        let json_path = logs_dir.join(format!("{candidate}.json"));
        if markdown_path.exists() || json_path.exists() {
            continue;
        }
        let json_file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&json_path);
        let mut json_file = match json_file {
            Ok(file) => file,
            Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(error) => return Err(HistoryError::Io(error)),
        };
        if let Err(error) = json_file
            .write_all(json.as_bytes())
            .and_then(|()| json_file.write_all(b"\n"))
            .and_then(|()| json_file.flush())
        {
            drop(json_file);
            let _ = fs::remove_file(&json_path);
            return Err(HistoryError::Io(error));
        }
        drop(json_file);
        let markdown_file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&markdown_path);
        let mut markdown_file = match markdown_file {
            Ok(file) => file,
            Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => {
                let _ = fs::remove_file(&json_path);
                continue;
            }
            Err(error) => {
                let _ = fs::remove_file(&json_path);
                return Err(HistoryError::Io(error));
            }
        };
        if let Err(error) = markdown_file
            .write_all(markdown.as_bytes())
            .and_then(|()| markdown_file.flush())
        {
            drop(markdown_file);
            let _ = fs::remove_file(&markdown_path);
            let _ = fs::remove_file(&json_path);
            return Err(HistoryError::Io(error));
        }
        return Ok(WrittenReport {
            base_name: candidate,
            markdown: markdown_path,
            json: json_path,
            invalid: !report.validity.valid,
        });
    }
    Err(HistoryError::TimestampExhausted(logs_dir.to_path_buf()))
}

/// One discovered log pair or partial artifact.
#[derive(Clone, Debug, PartialEq)]
pub struct HistoryEntry {
    /// Shared filename stem of the discovered artifacts.
    pub base_name: String,
    /// Sortable timestamp extracted from the filename.
    pub timestamp: String,
    /// Whether the filename carries the invalid marker.
    pub invalid_name: bool,
    /// Path to the Markdown artifact, if present.
    pub markdown_path: Option<PathBuf>,
    /// Path to the JSON artifact, if present.
    pub json_path: Option<PathBuf>,
    /// Parsed and validated structured report, if available.
    pub report: Option<BenchmarkReport>,
    /// Explanation when the JSON report could not be loaded.
    pub parse_error: Option<String>,
}

impl HistoryEntry {
    /// Return whether the entry may participate in automatic baselines.
    pub fn is_official(&self) -> bool {
        !self.invalid_name
            && self.parse_error.is_none()
            && self.markdown_path.is_some()
            && self.json_path.is_some()
            && self
                .report
                .as_ref()
                .is_some_and(|report| report.validity.valid)
    }

    /// Return an explanation when the entry cannot be official.
    pub fn unofficial_reason(&self) -> Option<String> {
        if self.invalid_name {
            return Some("filename marks the result invalid".to_owned());
        }
        if let Some(error) = &self.parse_error {
            return Some(format!("unparseable report: {error}"));
        }
        if self.markdown_path.is_none() || self.json_path.is_none() {
            return Some("Markdown/JSON report pair is incomplete".to_owned());
        }
        if self
            .report
            .as_ref()
            .is_some_and(|report| !report.validity.valid)
        {
            return Some("structured report is marked invalid".to_owned());
        }
        None
    }

    /// Return the full commit identifiers represented by this report.
    pub fn commits(&self) -> Vec<String> {
        self.report
            .as_ref()
            .map(|report| {
                report
                    .checkpoints
                    .iter()
                    .filter_map(|checkpoint| checkpoint.resolved_commit.clone())
                    .collect()
            })
            .unwrap_or_default()
    }
}

/// All entries discovered in one benchmark's `logs/` directory.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BenchmarkHistory {
    /// Directory scanned for report pairs.
    pub logs_dir: PathBuf,
    /// Discovered artifacts ordered by timestamp and filename.
    pub entries: Vec<HistoryEntry>,
    /// Problems encountered while discovering or reading logs.
    pub issues: Vec<String>,
}

impl BenchmarkHistory {
    /// Scan one logs directory. The scan is read-only and deterministic.
    pub fn load(logs_dir: impl Into<PathBuf>) -> Result<Self, HistoryError> {
        let logs_dir = logs_dir.into();
        let mut history = Self {
            logs_dir: logs_dir.clone(),
            entries: Vec::new(),
            issues: Vec::new(),
        };
        if !logs_dir.exists() {
            return Ok(history);
        }
        let mut files = Vec::new();
        for entry in fs::read_dir(&logs_dir)? {
            let entry = entry?;
            if entry.file_type()?.is_file() {
                files.push(entry.path());
            }
        }
        files.sort();
        #[derive(Default)]
        struct Pair {
            timestamp: String,
            invalid: bool,
            markdown: Option<PathBuf>,
            json: Option<PathBuf>,
        }
        let mut pairs: BTreeMap<String, Pair> = BTreeMap::new();
        for path in files {
            let Some(extension) = path.extension().and_then(|extension| extension.to_str()) else {
                continue;
            };
            if extension != "md" && extension != "json" {
                continue;
            }
            let Some(stem) = path.file_stem().and_then(|stem| stem.to_str()) else {
                history
                    .issues
                    .push(format!("non-UTF-8 log filename: {}", path.display()));
                continue;
            };
            if stem.starts_with('.') {
                continue;
            }
            let (timestamp, invalid) = match stem.strip_suffix(".invalid") {
                Some(timestamp) => (timestamp.to_owned(), true),
                None => (stem.to_owned(), false),
            };
            let pair = pairs.entry(stem.to_owned()).or_default();
            pair.timestamp = timestamp;
            pair.invalid |= invalid;
            if extension == "md" {
                if pair.markdown.is_some() {
                    history
                        .issues
                        .push(format!("multiple Markdown logs for {stem}"));
                }
                pair.markdown = Some(path);
            } else {
                if pair.json.is_some() {
                    history
                        .issues
                        .push(format!("multiple JSON logs for {stem}"));
                }
                pair.json = Some(path);
            }
        }
        for (base_name, pair) in pairs {
            let mut parse_error = None;
            let mut report = None;
            if let Some(json_path) = &pair.json {
                match fs::read_to_string(json_path)
                    .map_err(|error| error.to_string())
                    .and_then(|text| {
                        BenchmarkReport::from_json_str(&text).map_err(|error| error.to_string())
                    }) {
                    Ok(parsed) => report = Some(parsed),
                    Err(error) => {
                        parse_error = Some(error.clone());
                        history
                            .issues
                            .push(format!("{}: {error}", json_path.display()));
                    }
                }
            } else {
                history
                    .issues
                    .push(format!("{base_name}: Markdown log has no JSON companion"));
            }
            if pair.markdown.is_none() {
                history
                    .issues
                    .push(format!("{base_name}: JSON log has no Markdown companion"));
            }
            history.entries.push(HistoryEntry {
                timestamp: pair.timestamp,
                base_name,
                invalid_name: pair.invalid,
                markdown_path: pair.markdown,
                json_path: pair.json,
                report,
                parse_error,
            });
        }
        history
            .entries
            .sort_by(|left, right| left.base_name.cmp(&right.base_name));
        Ok(history)
    }

    /// Return official results sorted lexicographically by timestamp.
    pub fn official(&self) -> Vec<&HistoryEntry> {
        self.entries
            .iter()
            .filter(|entry| entry.is_official())
            .collect()
    }

    /// Return the first official result after timestamp ordering.
    pub fn first_official(&self) -> Option<&HistoryEntry> {
        self.official().into_iter().next()
    }

    /// Return the last official result after timestamp ordering. Callers must
    /// still verify compatibility before treating it as a baseline.
    pub fn last_official(&self) -> Option<&HistoryEntry> {
        self.official().into_iter().next_back()
    }

    /// Return official results associated with a full commit identifier.
    pub fn by_commit(&self, commit: &str) -> Vec<&HistoryEntry> {
        self.official()
            .into_iter()
            .filter(|entry| entry.commits().iter().any(|candidate| candidate == commit))
            .collect()
    }

    /// Compatibility context used for automatic baseline selection.
    pub fn compatible_in_context<'a>(
        &'a self,
        environment: &Environment,
        build: Option<&BuildMetadata>,
        definition: &BlbDefinition,
        implementation_fingerprint: Option<&str>,
        config: &BenchmarkConfig,
        modes: &[MetricMode],
    ) -> Vec<&'a HistoryEntry> {
        self.official()
            .into_iter()
            .filter(|entry| {
                let Some(report) = &entry.report else {
                    return false;
                };
                let expected_settings = definition.measurement.resolve_settings(config);
                report.benchmark.benchmark_id == definition.benchmark_id
                    && report.benchmark.benchmark_version == definition.benchmark_version
                    && report.benchmark.implementation_version == 1
                    && report.methodology.methodology_version == MEASUREMENT_METHODOLOGY_VERSION
                    && implementation_fingerprint.is_none_or(|fingerprint| {
                        report.source.implementation_fingerprint == fingerprint
                    })
                    && report.execution.parameters == definition.parameters
                    && report.execution.profile == config.profile.as_str()
                    && report.execution.settings == expected_settings
                    && report.execution.modes == modes
                    && report
                        .execution
                        .environment
                        .compatibility_with(environment)
                        .is_compatible()
                    && build_compatibility_issue(build, Some(&report.build)).is_none()
            })
            .collect()
    }

    /// Return official results compatible with the supplied environment,
    /// benchmark identity, implementation, methodology, and build settings.
    pub fn compatible<'a>(
        &'a self,
        environment: &Environment,
        benchmark_id: &str,
        benchmark_version: u32,
        implementation_version: u32,
        methodology_version: u32,
        build: Option<&BuildMetadata>,
    ) -> Vec<&'a HistoryEntry> {
        self.official()
            .into_iter()
            .filter(|entry| {
                let Some(report) = &entry.report else {
                    return false;
                };
                report.benchmark.benchmark_id == benchmark_id
                    && report.benchmark.benchmark_version == benchmark_version
                    && report.benchmark.implementation_version == implementation_version
                    && report.methodology.methodology_version == methodology_version
                    && report
                        .execution
                        .environment
                        .compatibility_with(environment)
                        .is_compatible()
                    && build_compatibility_issue(build, Some(&report.build)).is_none()
            })
            .collect()
    }

    /// Select the newest compatible official result; never fall back to an
    /// incompatible or invalid entry.
    pub fn latest_compatible<'a>(
        &'a self,
        environment: &Environment,
        benchmark_id: &str,
        benchmark_version: u32,
        implementation_version: u32,
        methodology_version: u32,
        build: Option<&BuildMetadata>,
    ) -> Option<&'a HistoryEntry> {
        self.compatible(
            environment,
            benchmark_id,
            benchmark_version,
            implementation_version,
            methodology_version,
            build,
        )
        .into_iter()
        .next_back()
    }

    /// Select the newest official result compatible with the full current
    /// definition, configuration, modes, environment, and build.
    #[allow(clippy::too_many_arguments)]
    pub fn latest_compatible_in_context<'a>(
        &'a self,
        environment: &Environment,
        build: Option<&BuildMetadata>,
        definition: &BlbDefinition,
        implementation_fingerprint: Option<&str>,
        config: &BenchmarkConfig,
        modes: &[MetricMode],
    ) -> Option<&'a HistoryEntry> {
        self.compatible_in_context(
            environment,
            build,
            definition,
            implementation_fingerprint,
            config,
            modes,
        )
        .into_iter()
        .next_back()
    }

    /// Return JSON-friendly summary records for CLI history output.
    pub fn summaries(&self) -> Vec<serde_json::Value> {
        self.entries
            .iter()
            .map(|entry| {
                let (benchmark_id, status, commits, validity) = match &entry.report {
                    Some(report) => (
                        serde_json::json!(report.benchmark.benchmark_id),
                        serde_json::json!(report.validity.valid),
                        serde_json::json!(entry.commits()),
                        serde_json::json!(report.validity.reasons),
                    ),
                    None => (
                        serde_json::Value::Null,
                        serde_json::json!(false),
                        serde_json::json!(Vec::<String>::new()),
                        serde_json::json!([entry
                            .parse_error
                            .clone()
                            .unwrap_or_else(|| "missing report".to_owned())]),
                    ),
                };
                serde_json::json!({
                    "base_name": entry.base_name,
                    "timestamp": entry.timestamp,
                    "official": entry.is_official(),
                    "invalid_name": entry.invalid_name,
                    "unofficial_reason": entry.unofficial_reason(),
                    "markdown": entry.markdown_path,
                    "json": entry.json_path,
                    "benchmark_id": benchmark_id,
                    "valid": status,
                    "reasons": validity,
                    "commits": commits,
                })
            })
            .collect()
    }
}

/// Human-readable per-benchmark history output.
pub fn render_history(history: &BenchmarkHistory, benchmark_id: &str) -> String {
    let mut output = String::new();
    output.push_str(&format!("Benchmark history for {benchmark_id}\n"));
    output.push_str(&format!("Logs: {}\n\n", history.logs_dir.display()));
    if history.entries.is_empty() {
        output.push_str("No recorded reports.\n");
    } else {
        output.push_str(&format!(
            "{:<28} {:<12} {:<10} {}\n",
            "timestamp", "official", "invalid", "commits/reason"
        ));
        for entry in &history.entries {
            let commits = entry.commits();
            let detail = if commits.is_empty() {
                entry.unofficial_reason().unwrap_or_else(|| "—".to_owned())
            } else {
                commits
                    .iter()
                    .map(|commit| commit[..commit.len().min(12)].to_owned())
                    .collect::<Vec<_>>()
                    .join(",")
            };
            output.push_str(&format!(
                "{:<28} {:<12} {:<10} {}\n",
                entry.base_name,
                if entry.is_official() { "yes" } else { "no" },
                if entry.invalid_name { "yes" } else { "no" },
                detail
            ));
        }
        if let Some(first) = history.first_official() {
            output.push_str(&format!("\nfirst official: {}\n", first.base_name));
        }
        if let Some(last) = history.last_official() {
            output.push_str(&format!("last official: {}\n", last.base_name));
        }
    }
    if !history.issues.is_empty() {
        output.push_str("\nIssues:\n");
        for issue in &history.issues {
            output.push_str(&format!("- {issue}\n"));
        }
    }
    output
}

/// Schema version check for manually selected old logs.
pub fn supported_schema_version() -> u32 {
    REPORT_SCHEMA_VERSION
}

/// Storage/log failure.
#[derive(Debug, Error)]
pub enum HistoryError {
    /// A filesystem operation failed.
    #[error("filesystem error: {0}")]
    Io(#[from] std::io::Error),
    /// The report failed schema validation or serialization.
    #[error("invalid report: {0}")]
    InvalidReport(String),
    /// No unused filename was found for the report pair.
    #[error("cannot allocate a collision-free report timestamp in {0}")]
    TimestampExhausted(PathBuf),
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::Environment;
    use crate::external::MEASUREMENT_METHODOLOGY_VERSION;
    use crate::external::ResultStatus;
    use crate::metadata::{BuildMetadata, SourceMetadata};
    use crate::metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricSummary, MetricTolerance, MetricUnit, MetricValue,
    };
    use crate::report::{
        ADAPTIVE_SAMPLING_POLICY, ALLOCATION_POLICY, BenchmarkIdentity, BenchmarkReport,
        COMPARABILITY_POLICY, ComparisonKind, ErrorKind, ExecutionMetadata, MethodologyMetadata,
        PERCENTILE_POLICY, REPORT_SCHEMA_VERSION, ReplayCheckpoint, ReplayMetadata,
        ReportCheckpoint, ReportCheckpointStatus, SAMPLE_POLICY, TIMER_POLICY, ToolkitMetadata,
        Validity, compare_checkpoints, replay_command,
    };
    use crate::settings::{BenchmarkParameters, WorkloadSettings};

    fn report(valid: bool, commit: &str) -> BenchmarkReport {
        let comparability = MetricComparability::new(
            "example:bench",
            1,
            1,
            MEASUREMENT_METHODOLOGY_VERSION,
            MetricMode::Latency,
            MetricAggregation::Median,
        );
        let definition = MetricDefinition::new(
            "latency",
            "Latency",
            MetricUnit::Nanoseconds,
            MetricDirection::LowerIsBetter,
            MetricTolerance::noisy(0.05),
            comparability,
        )
        .expect("definition");
        let metric = MetricValue::new(
            definition,
            MetricSummary::from_samples(&[10.0, 11.0], MetricAggregation::Median).expect("summary"),
        )
        .expect("metric");
        let build = BuildMetadata {
            toolkit_version: "test".to_owned(),
            methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
            rustc_version: Some("1.90.0".to_owned()),
            rustc_host: Some("x86_64-test".to_owned()),
            cargo_version: Some("cargo 1.90.0".to_owned()),
            target_triple: Some("x86_64-test".to_owned()),
            target_architecture: Some("x86_64".to_owned()),
            cargo_profile: "release".to_owned(),
            optimization_level: Some("3".to_owned()),
            debug_info: Some("0".to_owned()),
            debug_assertions: Some(false),
            lto: Some("false".to_owned()),
            codegen_units: Some(16),
            panic_strategy: Some("Unwind".to_owned()),
            features: Vec::new(),
            rustflags: None,
            rustflags_source: None,
            target_cpu: None,
            rustup_toolchain: None,
            target_features: Some("sse2".to_owned()),
            cargo_config_fingerprint: None,
            lockfile_fingerprint: Some("lock".to_owned()),
            dependency_fingerprint: None,
            build_command: Vec::new(),
        };
        let checkpoint = ReportCheckpoint {
            name: "HEAD".to_owned(),
            git_reference: "HEAD".to_owned(),
            resolved_commit: Some(commit.to_owned()),
            description: None,
            status: ReportCheckpointStatus::Measured,
            benchmark_status: Some(ResultStatus::Passed),
            source_clean: true,
            source_dirty_paths: Vec::new(),
            build: Some(build.clone()),
            calibration: None,
            runner_duration_ns: None,
            build_duration_ns: None,
            process_exit_code: None,
            metrics: vec![metric],
            notes: Vec::new(),
            details: BTreeMap::new(),
            error: None,
        };
        let checkpoints = vec![checkpoint];
        let (metric_definitions, tolerances) =
            BenchmarkReport::canonical_metric_metadata(&checkpoints);
        let identity = BenchmarkIdentity {
            crate_name: "example".to_owned(),
            benchmark_name: "bench".to_owned(),
            benchmark_id: "example:bench".to_owned(),
            benchmark_version: 1,
            implementation_version: 1,
            implementation_path: "crates/example/benches/performance/bench/bench.rs".to_owned(),
            target_name: "bench".to_owned(),
            title: "Example".to_owned(),
            description: "Example benchmark".to_owned(),
        };
        let environment = Environment::collect("test-environment").expect("environment");
        let settings = WorkloadSettings {
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 1_000_000,
            warmup_operations: 1,
            iterations: 2,
            repetitions: 1,
            batch_size: 1,
            seed: 1,
            max_workload_duration_ns: 60_000_000_000,
            max_samples: 3,
            sampling_budget_ns: 1_000_000_000,
            relative_sample_error: 0.05,
        };
        let mut validity = Validity::valid();
        if !valid {
            validity.invalidate("dirty source");
        }
        BenchmarkReport {
            schema_version: REPORT_SCHEMA_VERSION,
            report_id: format!("report-{commit}"),
            created_at: "2026-12-15T10:30:00Z".to_owned(),
            benchmark: identity.clone(),
            validity,
            source: SourceMetadata {
                repository_root: "/repo".to_owned(),
                implementation_commit: Some(commit.to_owned()),
                implementation_ref: Some("HEAD".to_owned()),
                implementation_dirty: !valid,
                implementation_dirty_paths: Vec::new(),
                definition_fingerprint: "def".to_owned(),
                implementation_fingerprint: "impl".to_owned(),
                workload_fingerprint: "workload".to_owned(),
                definition_path: None,
                benchmark_version: 1,
                implementation_version: 1,
                methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
            },
            toolkit: Some(ToolkitMetadata::current()),
            build,
            execution: ExecutionMetadata {
                started_at: "2026-12-15T10:30:00Z".to_owned(),
                finished_at: "2026-12-15T10:30:01Z".to_owned(),
                environment_id: "test-environment".to_owned(),
                environment,
                profile: "standard".to_owned(),
                settings: settings.clone(),
                parameters: BenchmarkParameters::new(),
                modes: vec![MetricMode::Latency],
                sequential: true,
                runner_processes: 1,
                checkpoint_order: vec!["HEAD".to_owned()],
                order_balanced: false,
            },
            methodology: MethodologyMetadata {
                toolkit_version: "test".to_owned(),
                protocol_version: 1,
                methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
                timer: TIMER_POLICY.to_owned(),
                sample_policy: SAMPLE_POLICY.to_owned(),
                percentile_policy: PERCENTILE_POLICY.to_owned(),
                allocation_policy: ALLOCATION_POLICY.to_owned(),
                comparability_policy: COMPARABILITY_POLICY.to_owned(),
                calibration: None,
                adaptive_sampling_policy: ADAPTIVE_SAMPLING_POLICY.to_owned(),
            },
            checkpoints,
            metric_definitions,
            comparisons: Vec::new(),
            tolerances,
            errors: Vec::new(),
            replay: ReplayMetadata {
                command: replay_command(&identity),
                benchmark: identity,
                checkpoints: vec![ReplayCheckpoint {
                    name: "HEAD".to_owned(),
                    git_reference: "HEAD".to_owned(),
                    resolved_commit: Some(commit.to_owned()),
                }],
                implementation_commit: Some(commit.to_owned()),
                definition_path: None,
                toolkit_commit: None,
                toolkit_fingerprint: None,
                implementation_fingerprint: "impl".to_owned(),
                workload_fingerprint: "workload".to_owned(),
                implementation_dirty: !valid,
                methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
                parameters: BenchmarkParameters::new(),
                settings,
                timeout_ms: 600_000,
                modes: vec![MetricMode::Latency],
                environment_id: "test-environment".to_owned(),
                rustc_version: Some("1.90.0".to_owned()),
                rustc_host: Some("x86_64-test".to_owned()),
                cargo_version: Some("cargo 1.90.0".to_owned()),
                target_triple: Some("x86_64-test".to_owned()),
                cargo_profile: "release".to_owned(),
                optimization_level: Some("3".to_owned()),
                debug_info: Some("0".to_owned()),
                debug_assertions: Some(false),
                lto: Some("false".to_owned()),
                codegen_units: Some(16),
                panic_strategy: Some("Unwind".to_owned()),
                target_features: Some("sse2".to_owned()),
                cargo_config_fingerprint: None,
                features: Vec::new(),
                rustflags: None,
                replay_of_report: None,
                reproducibility: None,
            },
        }
    }

    #[test]
    fn writes_pairs_without_overwriting_and_uses_invalid_suffixes() {
        let directory = tempfile::tempdir().expect("tempdir");
        let first = write_report_pair(&report(true, "a"), directory.path()).expect("first");
        let second = write_report_pair(&report(true, "b"), directory.path()).expect("second");
        assert_ne!(first.base_name, second.base_name);
        assert!(first.markdown.is_file() && first.json.is_file());
        assert!(second.markdown.is_file() && second.json.is_file());

        let invalid = report(false, "c");
        let written = write_report_pair(&invalid, directory.path()).expect("invalid");
        assert_eq!(written.base_name, "2026-12-15T10-30-00Z.invalid");
        assert!(
            written
                .markdown
                .ends_with("2026-12-15T10-30-00Z.invalid.md")
        );
        assert!(written.json.ends_with("2026-12-15T10-30-00Z.invalid.json"));

        let collided = write_report_pair(&invalid, directory.path()).expect("invalid collision");
        assert_eq!(collided.base_name, "2026-12-15T10-30-00Z-01.invalid");
        assert!(
            collided
                .markdown
                .ends_with("2026-12-15T10-30-00Z-01.invalid.md")
        );
        assert!(
            collided
                .json
                .ends_with("2026-12-15T10-30-00Z-01.invalid.json")
        );
    }

    #[test]
    fn history_excludes_invalid_and_incomplete_entries_from_official_baselines() {
        let directory = tempfile::tempdir().expect("tempdir");
        write_report_pair(&report(true, "a"), directory.path()).expect("valid");
        write_report_pair(&report(false, "b"), directory.path()).expect("invalid");
        fs::write(directory.path().join("2026-12-15T11-00-00Z.md"), "orphan").expect("orphan");
        let history = BenchmarkHistory::load(directory.path()).expect("history");
        let official = history.official();
        assert_eq!(official.len(), 1);
        assert_eq!(
            history
                .first_official()
                .and_then(|entry| entry.report.as_ref())
                .map(|report| report.checkpoints[0].resolved_commit.clone()),
            Some(Some("a".to_owned()))
        );
        assert_eq!(history.by_commit("b").len(), 0);
        assert_eq!(history.by_commit("a").len(), 1);
        assert!(!history.issues.is_empty());
    }

    #[test]
    fn compatible_baseline_selection_checks_environment_and_build() {
        let directory = tempfile::tempdir().expect("tempdir");
        let current = report(true, "a");
        write_report_pair(&current, directory.path()).expect("write");
        let mut different = report(true, "b");
        different.execution.environment.id = "other-environment".to_owned();
        write_report_pair(&different, directory.path()).expect("write");
        let history = BenchmarkHistory::load(directory.path()).expect("history");
        let compatible = history.compatible(
            &current.execution.environment,
            "example:bench",
            1,
            1,
            MEASUREMENT_METHODOLOGY_VERSION,
            Some(&current.build),
        );
        assert_eq!(compatible.len(), 1);
        assert_eq!(
            compatible[0].report.as_ref().expect("report").checkpoints[0]
                .resolved_commit
                .as_deref(),
            Some("a")
        );
        let _ = compare_checkpoints;
        let _ = ComparisonKind::Pairwise;
        let _ = ErrorKind::InvalidResult;
    }
}
