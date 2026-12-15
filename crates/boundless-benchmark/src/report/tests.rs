use super::*;
use std::collections::BTreeMap;

use crate::environment::Environment;
use crate::external::{MEASUREMENT_METHODOLOGY_VERSION, ResultStatus};
use crate::metadata::{BuildMetadata, SourceMetadata};
use crate::metric::{
    MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
    MetricStatus, MetricSummary, MetricTolerance, MetricUnit, MetricValue,
};
use crate::settings::{BenchmarkParameters, WorkloadSettings};

fn build() -> BuildMetadata {
    BuildMetadata {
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
        build_command: vec![
            "cargo".to_owned(),
            "build".to_owned(),
            "--release".to_owned(),
        ],
    }
}

fn checkpoint(name: &str, commit: &str, latency: f64, allocations: f64) -> ReportCheckpoint {
    let comparability = MetricComparability::new(
        "crate:bench",
        1,
        1,
        MEASUREMENT_METHODOLOGY_VERSION,
        MetricMode::Latency,
        MetricAggregation::Median,
    );
    let latency_definition = MetricDefinition::new(
        "latency_median",
        "Median latency",
        MetricUnit::Nanoseconds,
        MetricDirection::LowerIsBetter,
        MetricTolerance::noisy(0.05),
        comparability.clone(),
    )
    .expect("definition");
    let allocation_definition = MetricDefinition::new(
        "allocations",
        "Allocations",
        MetricUnit::Count,
        MetricDirection::LowerIsBetter,
        MetricTolerance::exact(),
        MetricComparability::new(
            "crate:bench",
            1,
            1,
            MEASUREMENT_METHODOLOGY_VERSION,
            MetricMode::Allocations,
            MetricAggregation::Single,
        ),
    )
    .expect("definition");
    ReportCheckpoint {
        name: name.to_owned(),
        git_reference: commit.to_owned(),
        resolved_commit: Some(commit.to_owned()),
        description: Some("checkpoint".to_owned()),
        status: ReportCheckpointStatus::Measured,
        benchmark_status: Some(ResultStatus::Passed),
        source_clean: true,
        source_dirty_paths: Vec::new(),
        build: Some(build()),
        calibration: None,
        runner_duration_ns: Some(1_000),
        build_duration_ns: Some(2_000),
        process_exit_code: Some(0),
        metrics: vec![
            MetricValue::new(
                latency_definition,
                MetricSummary::from_samples(
                    &[latency, latency, latency],
                    MetricAggregation::Median,
                )
                .expect("summary"),
            )
            .expect("value"),
            MetricValue::new(
                allocation_definition,
                MetricSummary::from_value(allocations).expect("summary"),
            )
            .expect("value"),
        ],
        notes: vec!["fixture note".to_owned()],
        details: BTreeMap::new(),
        error: None,
    }
}

fn report() -> BenchmarkReport {
    let checkpoints = vec![
        checkpoint(
            "first",
            "0123456789abcdef0123456789abcdef01234567",
            200.0,
            2.0,
        ),
        checkpoint(
            "current",
            "0123456789abcdef0123456789abcdef01234568",
            150.0,
            2.0,
        ),
    ];
    let comparisons = vec![compare_checkpoints(
        &checkpoints[0],
        &checkpoints[1],
        ComparisonKind::Pairwise,
    )];
    let (metric_definitions, tolerances) = BenchmarkReport::canonical_metric_metadata(&checkpoints);
    let identity = BenchmarkIdentity {
        crate_name: "example".to_owned(),
        benchmark_name: "bench".to_owned(),
        benchmark_id: "example:bench".to_owned(),
        benchmark_version: 1,
        implementation_version: 1,
        implementation_path: "crates/example/benches/performance/bench/bench.rs".to_owned(),
        target_name: "bench".to_owned(),
        title: "Example Benchmark".to_owned(),
        description: "Measures example work.".to_owned(),
    };
    let environment = Environment::collect("test-environment").expect("environment");
    let settings = WorkloadSettings {
        logical_tick_ns: 1_000_000,
        execution_budget_ns: 1_000_000,
        warmup_operations: 10,
        iterations: 100,
        repetitions: 3,
        batch_size: 10,
        seed: 1,
        max_workload_duration_ns: 60_000_000_000,
        max_samples: 5,
        sampling_budget_ns: 1_000_000_000,
        relative_sample_error: 0.05,
    };
    BenchmarkReport {
        schema_version: REPORT_SCHEMA_VERSION,
        report_id: "report".to_owned(),
        created_at: "2026-12-15T10:30:00Z".to_owned(),
        benchmark: identity.clone(),
        validity: Validity::valid(),
        source: SourceMetadata {
            repository_root: "/repo".to_owned(),
            implementation_commit: Some("0123456789abcdef0123456789abcdef01234567".to_owned()),
            implementation_ref: Some("HEAD".to_owned()),
            implementation_dirty: false,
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
        build: build(),
        execution: ExecutionMetadata {
            started_at: "2026-12-15T10:30:00Z".to_owned(),
            finished_at: "2026-12-15T10:31:00Z".to_owned(),
            environment_id: "test-environment".to_owned(),
            environment,
            profile: "standard".to_owned(),
            settings: settings.clone(),
            parameters: BenchmarkParameters::new(),
            modes: vec![MetricMode::Latency, MetricMode::Allocations],
            sequential: true,
            runner_processes: 2,
            checkpoint_order: vec!["first".to_owned(), "current".to_owned()],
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
        comparisons,
        tolerances,
        errors: Vec::new(),
        replay: ReplayMetadata {
            command: replay_command(&identity),
            benchmark: identity,
            checkpoints: vec![ReplayCheckpoint {
                name: "current".to_owned(),
                git_reference: "HEAD".to_owned(),
                resolved_commit: Some("0123456789abcdef0123456789abcdef01234568".to_owned()),
            }],
            implementation_commit: None,
            definition_path: None,
            toolkit_commit: None,
            toolkit_fingerprint: None,
            implementation_fingerprint: "impl".to_owned(),
            workload_fingerprint: "workload".to_owned(),
            implementation_dirty: false,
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
fn report_round_trips_and_markdown_uses_computed_results() {
    let report = report();
    report.validate().expect("valid report");
    let json = report.to_json_pretty().expect("json");
    let decoded = BenchmarkReport::from_json_str(&json).expect("decode");
    assert_eq!(decoded, report);
    let markdown = report.render_markdown();
    assert!(markdown.contains("# Example Benchmark"));
    assert!(markdown.contains("**Status:** Valid"));
    assert!(markdown.contains("Median latency"));
    assert!(markdown.contains("improved"));
    assert!(markdown.contains("## Replay"));
    assert!(!markdown.contains("zero baseline"));
}

#[test]
fn invalid_naming_and_zero_baseline_handling() {
    let mut report = report();
    report.validity = Validity::invalid("working tree is dirty");
    assert_eq!(report.file_base_name(), "2026-12-15T10-30-00Z.invalid");
    report.validate().expect("valid invalid report");
    let baseline = report.checkpoints[0].clone();
    let mut candidate = report.checkpoints[1].clone();
    candidate.metrics[1].summary = MetricSummary::from_value(3.0).expect("summary");
    let comparison = compare_checkpoints(&baseline, &candidate, ComparisonKind::Pairwise);
    let allocation = comparison
        .metrics
        .iter()
        .find(|metric| metric.metric_id == "allocations")
        .expect("metric");
    assert_eq!(allocation.status, MetricStatus::Regressed);
    assert_eq!(allocation.percent_difference, Some(50.0));
}

#[test]
fn incompatible_builds_do_not_produce_metric_deltas() {
    let baseline = checkpoint("a", "aaaa", 100.0, 1.0);
    let mut candidate = checkpoint("b", "bbbb", 80.0, 1.0);
    candidate.build.as_mut().expect("build").features = vec!["different".to_owned()];
    let comparison = compare_checkpoints(&baseline, &candidate, ComparisonKind::Pairwise);
    assert!(!comparison.comparable);
    assert_eq!(comparison.status, OverallComparisonStatus::NotComparable);
    assert!(comparison.metrics.is_empty());
}
