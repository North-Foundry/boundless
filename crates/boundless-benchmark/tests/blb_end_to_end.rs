//! End-to-end tests for `.blb` discovery, historical builds, reports, logs,
//! dirty-result policy, and replay using a controlled temporary Git repository.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use boundless_benchmark::blb;
use boundless_benchmark::config::{BenchmarkConfig, Profile};
use boundless_benchmark::external_runner::{self, BlbRunOptions, BlbSelection};
use boundless_benchmark::git::GitRepository;
use boundless_benchmark::history::BenchmarkHistory;
use boundless_benchmark::metadata::source_status;
use boundless_benchmark::replay::{self, ReplayOptions};
use boundless_benchmark::report::{OverallComparisonStatus, ReplayStatus, ReportCheckpointStatus};

const BENCHMARK_SOURCE: &str = r#"use std::hint::black_box;

use boundless_benchmark::external::{
    ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult, run_main,
    MEASUREMENT_METHODOLOGY_VERSION,
};
use boundless_benchmark::measurement::sampling::sample_average_ns;
use boundless_benchmark::metric::{
    MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
    MetricTolerance, MetricUnit, MetricValue,
};

const ID: &str = "demo:computation";

struct DemoBenchmark;

impl ExternalBenchmark for DemoBenchmark {
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: ID.to_owned(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency],
        }
    }

    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let warmup = request.settings.warmup_operations.min(1_000);
        let iterations = request.settings.iterations.clamp(1, 1_000);
        let repetitions = request.settings.repetitions.clamp(1, 5);
        let samples = sample_average_ns(warmup, iterations, repetitions, || {
            black_box(demo::compute(black_box(7)));
        })
        .expect("samples");
        let definition = MetricDefinition::new(
            "compute_latency",
            "Compute latency",
            MetricUnit::Nanoseconds,
            MetricDirection::LowerIsBetter,
            MetricTolerance::noisy(0.05),
            MetricComparability::new(
                ID,
                1,
                1,
                MEASUREMENT_METHODOLOGY_VERSION,
                MetricMode::Latency,
                MetricAggregation::Median,
            )
            .with_parameter("warmup", warmup.to_string())
            .with_parameter("iterations", iterations.to_string())
            .with_parameter("repetitions", repetitions.to_string()),
        )
        .expect("definition");
        let value = MetricValue::from_samples(definition, &samples).expect("metric");
        // Preserve the actual implementation result for each pass so that
        // timing noise cannot conceal a binary reused for the wrong revision.
        let answer = MetricDefinition::new(
            "answer", "Computed value", MetricUnit::Count, MetricDirection::Neutral,
            MetricTolerance::noisy(0.05), value.definition.comparability.clone(),
        ).unwrap();
        let answer = MetricValue::from_samples(answer, &[demo::compute(7) as f64]).unwrap();
        ExternalResult::passed(&self.identity(), vec![value, answer]).expect("result")
    }
}

fn main() {
    run_main(DemoBenchmark);
}
"#;

struct ScratchRepository {
    path: PathBuf,
}

impl ScratchRepository {
    fn create() -> Self {
        let path = std::env::temp_dir().join(format!(
            "boundless-benchmark-blb-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("scratch directory");
        let repository = Self { path };
        repository.git(&["init", "--quiet"]);
        repository.git(&["config", "user.name", "Boundless Benchmark Test"]);
        repository.git(&["config", "user.email", "benchmark@example.invalid"]);
        repository
    }

    fn path(&self) -> &Path {
        &self.path
    }

    fn write(&self, relative: &str, contents: &str) {
        let path = self.path.join(relative);
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).expect("parent directory");
        }
        fs::write(path, contents).expect("write fixture");
    }

    fn commit(&self, message: &str) -> String {
        self.git(&["add", "."]);
        self.git(&["commit", "--quiet", "-m", message]);
        self.output(&["rev-parse", "HEAD"]).trim().to_owned()
    }

    fn git(&self, arguments: &[&str]) {
        let output = Command::new("git")
            .current_dir(&self.path)
            .args(arguments)
            .output()
            .expect("git command");
        assert!(
            output.status.success(),
            "git {:?} failed: {}",
            arguments,
            String::from_utf8_lossy(&output.stderr)
        );
    }

    fn output(&self, arguments: &[&str]) -> String {
        let output = Command::new("git")
            .current_dir(&self.path)
            .args(arguments)
            .output()
            .expect("git command");
        assert!(output.status.success(), "git command failed");
        String::from_utf8(output.stdout).expect("utf8")
    }

    fn worktree_count(&self) -> usize {
        self.output(&["worktree", "list", "--porcelain"])
            .lines()
            .filter(|line| line.starts_with("worktree "))
            .count()
    }
}

impl Drop for ScratchRepository {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn fixture_repository() -> (ScratchRepository, String, String) {
    let repository = ScratchRepository::create();
    repository.write(
        "crates/demo/Cargo.toml",
        r#"[package]
name = "demo"
version = "0.1.0"
edition = "2024"
"#,
    );
    repository.write(
        "crates/demo/src/lib.rs",
        "pub fn compute(value: u64) -> u64 { value.wrapping_add(1) }\n",
    );
    let first = repository.commit("first implementation");

    repository.write(
        "crates/demo/src/lib.rs",
        "pub fn compute(value: u64) -> u64 { value.wrapping_add(2) }\n",
    );
    repository.write(
        "crates/demo/benches/performance/computation/computation.rs",
        BENCHMARK_SOURCE,
    );
    repository.write(
        "crates/demo/benches/performance/computation/logs/.gitkeep",
        "",
    );
    repository.write(
        "crates/demo/benches/performance/computation/computation.blb",
        &format!(
            r#"# Demo computation latency

Measures a small public computation through the crate API.

>>> checkpoint first {first}
First compute implementation.

>>> setting modes latency
"#
        ),
    );
    let second = repository.commit("add computation benchmark");
    (repository, first, second)
}

fn run_options(repository: &ScratchRepository, selection: BlbSelection) -> BlbRunOptions {
    BlbRunOptions {
        repository_root: repository.path().to_path_buf(),
        profile: Profile::Smoke,
        config: BenchmarkConfig::for_profile(Profile::Smoke),
        selection,
        modes_override: None,
        timeout_ms_override: Some(120_000),
        save_logs: true,
        original_command: vec!["boundless-benchmark".to_owned(), "run".to_owned()],
        env_overrides: Vec::new(),
        replay: None,
        parameters_override: None,
        settings_override: None,
        source_override: None,
        pairwise_override: None,
    }
}

#[test]
fn clean_historical_comparison_dirty_policy_logs_and_replay_work_end_to_end() {
    let (repository, first, second) = fixture_repository();
    let git = GitRepository::discover(repository.path()).expect("repository");
    let worktrees_before = repository.worktree_count();
    let definitions = blb::discover(&[], repository.path()).expect("discover");
    assert_eq!(definitions.len(), 1);
    let definition = &definitions[0];
    assert_eq!(definition.benchmark_id, "demo:computation");

    let outcome = external_runner::run_benchmark(
        &run_options(
            &repository,
            BlbSelection::Revisions {
                baseline: "first".to_owned(),
                candidate: "HEAD".to_owned(),
            },
        ),
        definition,
    )
    .expect("historical run");
    let report = &outcome.report;
    report.validate().expect("valid report");
    assert!(
        report.validity.valid,
        "reasons: {:?}",
        report.validity.reasons
    );
    assert_eq!(report.checkpoints.len(), 2);
    assert_eq!(report.checkpoints[0].name, "first");
    assert_eq!(
        report.checkpoints[0].resolved_commit.as_deref(),
        Some(first.as_str())
    );
    assert_eq!(report.checkpoints[1].name, "HEAD");
    assert_eq!(
        report.checkpoints[1].resolved_commit.as_deref(),
        Some(second.as_str())
    );
    assert!(
        report
            .checkpoints
            .iter()
            .all(|checkpoint| checkpoint.status == ReportCheckpointStatus::Measured)
    );
    assert_eq!(report.checkpoints[0].metrics.len(), 2);
    assert_eq!(report.checkpoints[1].metrics.len(), 2);
    for (checkpoint, expected) in report.checkpoints.iter().zip([8., 9.]) {
        let answers = checkpoint
            .metrics
            .iter()
            .find(|m| m.definition.id == "answer")
            .unwrap();
        assert_eq!(
            answers.observations.as_deref(),
            Some([expected, expected].as_slice())
        );
    }
    assert_eq!(report.execution.settings.warmup_operations, 100);
    assert_eq!(report.execution.settings.iterations, 1_000);
    assert_eq!(report.execution.settings.repetitions, 1);
    for checkpoint in &report.checkpoints {
        let parameters = &checkpoint.metrics[0].definition.comparability.parameters;
        assert_eq!(parameters.get("warmup").map(String::as_str), Some("100"));
        assert_eq!(
            parameters.get("iterations").map(String::as_str),
            Some("1000")
        );
        assert_eq!(parameters.get("repetitions").map(String::as_str), Some("1"));
    }
    assert!(report.execution.order_balanced);
    assert_eq!(
        report.execution.checkpoint_order,
        vec!["first", "HEAD", "HEAD", "first"]
    );
    assert_eq!(report.comparisons.len(), 1);
    assert!(report.comparisons[0].comparable);
    assert_eq!(report.comparisons[0].metrics.len(), 2);
    assert_ne!(
        report.comparisons[0].status,
        OverallComparisonStatus::Failed
    );
    let written = outcome.written.expect("written pair");
    assert!(written.markdown.is_file() && written.json.is_file());
    assert!(!written.invalid);
    let markdown = fs::read_to_string(&written.markdown).expect("markdown");
    assert!(markdown.contains("## Results"));
    assert!(markdown.contains("## Comparisons"));
    assert!(markdown.contains("## Replay"));
    assert!(markdown.contains(&first));
    assert!(markdown.contains(&second));
    assert!(
        !source_status(&git).expect("status").dirty,
        "logs must not invalidate the source snapshot"
    );
    assert_eq!(repository.worktree_count(), worktrees_before);

    // A dirty worktree produces a readable report but never an official log.
    repository.write("scratch-dirty.txt", "uncommitted\n");
    let dirty = external_runner::run_benchmark(
        &run_options(&repository, BlbSelection::Worktree),
        definition,
    )
    .expect("dirty run");
    assert!(!dirty.report.validity.valid);
    assert!(
        dirty
            .report
            .validity
            .reasons
            .iter()
            .any(|reason| reason.contains("dirty"))
    );
    let dirty_written = dirty.written.expect("invalid report pair");
    assert!(dirty_written.invalid);
    assert!(
        dirty_written
            .markdown
            .to_string_lossy()
            .contains(".invalid.md")
    );
    assert!(
        dirty_written
            .json
            .to_string_lossy()
            .contains(".invalid.json")
    );
    fs::remove_file(repository.path().join("scratch-dirty.txt")).expect("remove dirty marker");

    let history = BenchmarkHistory::load(&definition.logs_dir).expect("history");
    assert_eq!(history.official().len(), 1);
    assert!(history.entries.iter().any(|entry| entry.invalid_name));
    assert!(history.first_official().is_some());
    assert!(history.last_official().is_some());

    // Replay reconstructs commits, parameters, settings, and configuration from
    // the structured report and records a fresh report pair.
    let replay = replay::execute_replay(&ReplayOptions {
        report_path: written.json.clone(),
        current_dir: repository.path().to_path_buf(),
        allow_current_toolchain: false,
        allow_changed_implementation: false,
        save_logs: true,
        timeout_ms_override: Some(120_000),
        original_command: vec!["boundless-benchmark".to_owned(), "replay".to_owned()],
    })
    .expect("replay");
    assert_eq!(
        replay.plan.reproducibility.status,
        ReplayStatus::Restored,
        "replay reasons: {:?}",
        replay.plan.reproducibility.reasons
    );
    let replayed = replay.outcome.expect("replay ran").report;
    assert!(replayed.validity.valid);
    assert_eq!(replayed.checkpoints.len(), 2);
    assert_eq!(
        replayed.checkpoints[0].resolved_commit.as_deref(),
        Some(first.as_str())
    );
    assert_eq!(
        replayed.checkpoints[1].resolved_commit.as_deref(),
        Some(second.as_str())
    );
    assert_eq!(
        replayed
            .replay
            .reproducibility
            .as_ref()
            .expect("replay status")
            .status,
        ReplayStatus::Restored
    );
    let history_after = BenchmarkHistory::load(&definition.logs_dir).expect("history");
    assert_eq!(history_after.official().len(), 2);
    assert_eq!(repository.worktree_count(), worktrees_before);

    // Replay remains true historical replay even after the benchmark
    // implementation moves forward in the repository.
    let modified_source = BENCHMARK_SOURCE.replace(
        "black_box(demo::compute(black_box(7)));",
        "let value = demo::compute(black_box(7)); black_box(value.wrapping_mul(3));",
    );
    assert_ne!(modified_source, BENCHMARK_SOURCE);
    repository.write(
        "crates/demo/benches/performance/computation/computation.rs",
        &modified_source,
    );
    let modified = repository.commit("change benchmark implementation");
    assert_ne!(
        definition.implementation_fingerprint().ok(),
        Some(report.source.implementation_fingerprint.clone())
    );
    let replay_after_change = replay::execute_replay(&ReplayOptions {
        report_path: written.json.clone(),
        current_dir: repository.path().to_path_buf(),
        allow_current_toolchain: false,
        allow_changed_implementation: false,
        save_logs: false,
        timeout_ms_override: Some(120_000),
        original_command: vec!["boundless-benchmark".to_owned(), "replay".to_owned()],
    })
    .expect("replay after benchmark change");
    assert_eq!(
        replay_after_change.plan.reproducibility.status,
        ReplayStatus::Restored,
        "replay reasons: {:?}",
        replay_after_change.plan.reproducibility.reasons
    );
    let replayed_after_change = replay_after_change
        .outcome
        .expect("historical replay ran")
        .report;
    assert!(replayed_after_change.validity.valid);
    assert_eq!(
        replayed_after_change
            .source
            .implementation_commit
            .as_deref(),
        Some(second.as_str())
    );
    assert_ne!(
        replayed_after_change
            .source
            .implementation_commit
            .as_deref(),
        Some(modified.as_str())
    );
    assert_eq!(
        replayed_after_change.source.implementation_fingerprint,
        report.source.implementation_fingerprint
    );
    assert_eq!(
        replayed_after_change.checkpoints[0]
            .resolved_commit
            .as_deref(),
        Some(first.as_str())
    );
    assert_eq!(
        replayed_after_change.checkpoints[1]
            .resolved_commit
            .as_deref(),
        Some(second.as_str())
    );
    assert_eq!(repository.worktree_count(), worktrees_before);

    // A report whose original toolkit commit cannot be resolved is refused
    // with a structured non-executable plan instead of substituting current
    // sources.
    let mut unreproducible: serde_json::Value =
        serde_json::from_str(&fs::read_to_string(&written.json).expect("report JSON"))
            .expect("JSON value");
    unreproducible["replay"]["toolkit_commit"] =
        serde_json::json!("0000000000000000000000000000000000000000");
    unreproducible["toolkit"]["commit"] =
        serde_json::json!("0000000000000000000000000000000000000000");
    let refusal_path = repository.path().join("unreproducible-report.json");
    fs::write(
        &refusal_path,
        serde_json::to_string_pretty(&unreproducible).expect("JSON text"),
    )
    .expect("refusal report");
    let refusal = replay::execute_replay(&ReplayOptions {
        report_path: refusal_path,
        current_dir: repository.path().to_path_buf(),
        allow_current_toolchain: false,
        allow_changed_implementation: false,
        save_logs: false,
        timeout_ms_override: Some(120_000),
        original_command: vec!["boundless-benchmark".to_owned(), "replay".to_owned()],
    })
    .expect("structured refusal");
    assert!(!refusal.plan.executable);
    assert!(refusal.outcome.is_none());
    assert_eq!(
        refusal.plan.reproducibility.status,
        ReplayStatus::NotReproducible
    );
    assert!(
        refusal
            .plan
            .reproducibility
            .reasons
            .iter()
            .any(|reason| reason.contains("toolkit commit"))
    );
    assert_eq!(repository.worktree_count(), worktrees_before);

    // A historical revision whose public API no longer matches the benchmark
    // is reported as incompatible rather than silently adapted.
    repository.write(
        "crates/demo/src/lib.rs",
        "pub fn compute_v2(value: u64) -> u64 { value.wrapping_add(2) }\n",
    );
    let incompatible = repository.commit("incompatible API change");
    let mut incompatible_options = run_options(
        &repository,
        BlbSelection::References(vec![incompatible.clone()]),
    );
    incompatible_options.save_logs = false;
    let incompatible_outcome = external_runner::run_benchmark(&incompatible_options, definition)
        .expect("incompatible run");
    assert!(!incompatible_outcome.report.validity.valid);
    assert_eq!(
        incompatible_outcome.report.checkpoints[0].status,
        ReportCheckpointStatus::Incompatible
    );
    let error = incompatible_outcome.report.checkpoints[0]
        .error
        .as_ref()
        .expect("incompatibility error");
    assert!(error.message.contains("cargo build failed"));
    assert!(
        error
            .diagnostics
            .as_deref()
            .is_some_and(|diagnostics| diagnostics.contains("error[E"))
    );
    assert_eq!(repository.worktree_count(), worktrees_before);
}
