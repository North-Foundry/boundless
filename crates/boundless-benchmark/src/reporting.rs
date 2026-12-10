//! Plain terminal and Markdown reporting for historical runs and comparisons.

use std::fmt::Write as _;

use crate::comparison::{ComparisonStatus, DefinitionComparison, MetricStatus, RunComparison};
use crate::config::PolicyMode;
use crate::orchestrator::OrchestrationOutcome;
use crate::results::{BenchmarkResult, BenchmarkRun, CheckpointStatus, ResultStatus};
use crate::storage::StoredRun;

/**
 * Render a complete run with one chronological checkpoint table per definition.
 */
pub fn render_run(run: &BenchmarkRun) -> String {
    let mut output = String::new();
    let _ = writeln!(output, "Boundless Benchmark");
    let _ = writeln!(
        output,
        "Revision: {}  Environment: {}  Profile: {}",
        run.orchestrator_revision.short_commit(),
        run.environment.id,
        run.configuration.profile
    );
    if let Some(calibration) = &run.calibration {
        let _ = writeln!(
            output,
            "Timer: now overhead {:.1} ns, resolution {} ns, black_box {:.1} ns",
            calibration.now_overhead_ns,
            calibration.instant_resolution_ns,
            calibration.black_box_overhead_ns
        );
    }
    for definition in &run.definitions {
        let _ = writeln!(
            output,
            "\n{} — {}\n{}",
            definition.file, definition.title, definition.description
        );
        let _ = writeln!(
            output,
            "{:<18} {:<10} {:<12} {:>10} {:>10} {:>10} {:>10} {:>10}",
            "checkpoint", "commit", "status", "P50", "P99", "alloc/op", "budget P99", "delta P50"
        );
        let mut previous: Option<&BenchmarkResult> = None;
        for checkpoint in &definition.checkpoints {
            let commit = checkpoint
                .resolved_commit
                .as_deref()
                .map(|commit| &commit[..commit.len().min(10)])
                .unwrap_or("—");
            match (&checkpoint.status, &checkpoint.measurement) {
                (CheckpointStatus::Measured, Some(measurement)) => {
                    let p50 = measurement
                        .latency
                        .as_ref()
                        .map(|latency| format_latency(latency.median_ns))
                        .unwrap_or_else(|| "—".to_owned());
                    let p99 = measurement
                        .latency
                        .as_ref()
                        .and_then(|latency| latency.p99_ns)
                        .map(format_latency)
                        .unwrap_or_else(|| "—".to_owned());
                    let allocations = measurement
                        .allocations
                        .as_ref()
                        .map(|allocations| {
                            format!("{:.2}", allocations.allocations_per_operation())
                        })
                        .unwrap_or_else(|| "—".to_owned());
                    let budget = measurement
                        .budget
                        .as_ref()
                        .map(|budget| {
                            format!(
                                "{:.2}%",
                                budget
                                    .p99_utilization_percent
                                    .unwrap_or(budget.max_utilization_percent)
                            )
                        })
                        .unwrap_or_else(|| "—".to_owned());
                    let delta = previous
                        .and_then(|previous| {
                            previous.latency.as_ref().zip(measurement.latency.as_ref())
                        })
                        .and_then(|(previous, current)| {
                            (previous.median_ns != 0).then(|| {
                                (current.median_ns as f64 - previous.median_ns as f64)
                                    / previous.median_ns as f64
                                    * 100.0
                            })
                        })
                        .map(|delta| format!("{delta:+.2}%"))
                        .unwrap_or_else(|| "—".to_owned());
                    let status = if measurement.status == ResultStatus::Failed {
                        "FAILED"
                    } else {
                        "measured"
                    };
                    let _ = writeln!(
                        output,
                        "{:<18} {:<10} {:<12} {:>10} {:>10} {:>10} {:>10} {:>10}",
                        checkpoint.name, commit, status, p50, p99, allocations, budget, delta
                    );
                    if let Some(annotation) = &checkpoint.annotation {
                        let _ = writeln!(output, "  {}", annotation);
                    }
                    if let Some(note) = measurement
                        .workload
                        .as_ref()
                        .and_then(|details| details.note.as_deref())
                    {
                        let _ = writeln!(output, "  {}", compact(note, 180));
                    }
                    if let Some(error) = &measurement.error {
                        let _ = writeln!(output, "  correctness: {error}");
                    }
                    previous = Some(measurement);
                }
                (status, _) => {
                    let label = match status {
                        CheckpointStatus::Unsupported => "UNSUPPORTED",
                        CheckpointStatus::Failed => "ERROR",
                        CheckpointStatus::Measured => "measured",
                    };
                    let _ = writeln!(
                        output,
                        "{:<18} {:<10} {:<12} {:>10} {:>10} {:>10} {:>10} {:>10}",
                        checkpoint.name, commit, label, "—", "—", "—", "—", "—"
                    );
                    if let Some(error) = &checkpoint.error {
                        let _ = writeln!(output, "  {}", compact(error, 140));
                    }
                    previous = None;
                }
            }
        }
    }
    output
}

/**
 * Render ordered checkpoint comparisons with deltas.
 */
pub fn render_definition_comparison(comparison: &DefinitionComparison) -> String {
    let mut output = String::new();
    let _ = writeln!(output, "{} — {}", comparison.file, comparison.title);
    let _ = writeln!(
        output,
        "{:<18} {:<10} {:>10} {:>10} {:>12} {:>10}",
        "checkpoint", "commit", "P50", "P99", "alloc/op", "status"
    );
    for row in &comparison.checkpoints {
        let commit = row
            .commit
            .as_deref()
            .map(|commit| &commit[..commit.len().min(10)])
            .unwrap_or("—");
        let p50 = metric_value(row, "latency_median").map(format_metric);
        let p99 = metric_value(row, "latency_p99").map(format_metric);
        let allocations =
            metric_value(row, "allocations_per_operation").map(|value| format!("{value:.2}"));
        let status = row
            .metrics
            .iter()
            .find(|metric| metric.metric == "latency_median")
            .map(|metric| metric.status.as_str())
            .unwrap_or_else(|| row.measurement_status.as_str());
        let _ = writeln!(
            output,
            "{:<18} {:<10} {:>10} {:>10} {:>12} {:>10}",
            row.checkpoint,
            commit,
            p50.unwrap_or_else(|| "—".to_owned()),
            p99.unwrap_or_else(|| "—".to_owned()),
            allocations.unwrap_or_else(|| "—".to_owned()),
            status
        );
        if let Some(error) = &row.error {
            let _ = writeln!(output, "  {}", compact(error, 140));
        }
    }
    output
}

/**
 * Render a two-run comparison table.
 */
pub fn render_run_comparison(comparison: &RunComparison) -> String {
    let mut output = String::new();
    let _ = writeln!(
        output,
        "Comparison: {} -> {}",
        comparison.baseline_run_id, comparison.candidate_run_id
    );
    let _ = writeln!(
        output,
        "Environment compatible: {}  Policy: {}",
        comparison.environment_compatible,
        match comparison.policy_mode {
            PolicyMode::Warn => "warn",
            PolicyMode::Strict => "strict",
        }
    );
    if !comparison.environment_mismatches.is_empty() {
        let _ = writeln!(
            output,
            "Environment mismatches: {:?}",
            comparison.environment_mismatches
        );
    }
    let _ = writeln!(
        output,
        "{:<44} {:<24} {:>12} {:>12} {:>12} {:>12}",
        "benchmark", "metric", "baseline", "candidate", "change", "status"
    );
    for definition in &comparison.definitions {
        if definition.metrics.is_empty() {
            let _ = writeln!(
                output,
                "{:<44} {:<24} {:>12} {:>12} {:>12} {:<12}",
                truncate(&definition.file, 44),
                "—",
                "—",
                "—",
                "—",
                definition.status.as_str()
            );
            if let Some(error) = &definition.error {
                let _ = writeln!(output, "  {}", compact(error, 140));
            }
            continue;
        }
        for metric in &definition.metrics {
            let change = metric
                .percent_difference
                .map(|value| format!("{value:+.2}%"))
                .or_else(|| {
                    metric
                        .absolute_difference
                        .map(|value| format!("{value:+.3}"))
                })
                .unwrap_or_else(|| "—".to_owned());
            let _ = writeln!(
                output,
                "{:<44} {:<24} {:>12} {:>12} {:>12} {:<12}",
                truncate(&definition.file, 44),
                metric.metric,
                metric
                    .baseline
                    .map(|value| format_metric_for(&metric.metric, value))
                    .unwrap_or_else(|| "—".to_owned()),
                metric
                    .candidate
                    .map(|value| format_metric_for(&metric.metric, value))
                    .unwrap_or_else(|| "—".to_owned()),
                change,
                metric.status.as_str()
            );
        }
    }
    let _ = writeln!(
        output,
        "\nResult: {} improved, {} regressed, {} unchanged, {} new, {} missing, {} incompatible, {} unsupported, {} insufficient, {} failed{}",
        comparison.improved,
        comparison.regressed,
        comparison.unchanged,
        comparison.new,
        comparison.missing,
        comparison.incompatible,
        comparison.unsupported,
        comparison.insufficient,
        comparison.failed,
        if comparison.blocking {
            " (blocking)"
        } else {
            ""
        }
    );
    output
}

/**
 * Render the compact stored-run history.
 */
pub fn render_history(runs: &[StoredRun], filter: Option<&str>) -> String {
    let mut output = String::new();
    let _ = writeln!(
        output,
        "{:<24} {:<12} {:<10} {:<12} {:>8}",
        "run", "created", "profile", "environment", "defs"
    );
    for stored in runs {
        if let Some(filter) = filter
            && !stored
                .run
                .definitions
                .iter()
                .any(|definition| definition.workload_id.contains(filter))
        {
            continue;
        }
        let _ = writeln!(
            output,
            "{:<24} {:<12} {:<10} {:<12} {:>8}",
            stored.run.run_id,
            stored
                .run
                .created_at
                .get(..10)
                .unwrap_or(&stored.run.created_at),
            stored.run.configuration.profile,
            stored.run.environment.id,
            stored.run.definitions.len()
        );
    }
    output
}

/**
 * Render a Markdown summary suitable for a CI job summary.
 */
pub fn render_markdown(run: &BenchmarkRun) -> String {
    let mut output = String::new();
    let _ = writeln!(output, "# Boundless benchmark results\n");
    let _ = writeln!(
        output,
        "- Run: '{}'\n- Revision: '{}'\n- Environment: '{}'\n- Profile: '{}'",
        run.run_id,
        run.orchestrator_revision.short_commit(),
        run.environment.id,
        run.configuration.profile
    );
    for definition in &run.definitions {
        let _ = writeln!(
            output,
            "\n## {}\n\n'{}'\n\n| Checkpoint | Commit | Status | P50 | P99 | Alloc/op | Details |",
            definition.title, definition.file
        );
        let _ = writeln!(output, "| --- | --- | --- | ---: | ---: | ---: | --- |");
        for checkpoint in &definition.checkpoints {
            let commit = checkpoint
                .resolved_commit
                .as_deref()
                .map(|commit| &commit[..commit.len().min(10)])
                .unwrap_or("—");
            let (status, p50, p99, allocations, details) = match &checkpoint.measurement {
                Some(measurement) => (
                    measurement.status.as_str(),
                    measurement
                        .latency
                        .as_ref()
                        .map(|latency| format_latency(latency.median_ns))
                        .unwrap_or_else(|| "—".to_owned()),
                    measurement
                        .latency
                        .as_ref()
                        .and_then(|latency| latency.p99_ns)
                        .map(format_latency)
                        .unwrap_or_else(|| "—".to_owned()),
                    measurement
                        .allocations
                        .as_ref()
                        .map(|allocations| {
                            format!("{:.2}", allocations.allocations_per_operation())
                        })
                        .unwrap_or_else(|| "—".to_owned()),
                    measurement
                        .workload
                        .as_ref()
                        .and_then(|details| details.note.as_deref())
                        .map(|note| truncate(note, 160))
                        .unwrap_or_else(|| "—".to_owned()),
                ),
                None => (
                    checkpoint.status.as_str(),
                    "—".into(),
                    "—".into(),
                    "—".into(),
                    "—".into(),
                ),
            };
            let _ = writeln!(
                output,
                "| {} | '{}' | {} | {} | {} | {} | {} |",
                checkpoint.name, commit, status, p50, p99, allocations, details
            );
        }
    }
    output
}

fn metric_value(row: &crate::comparison::CheckpointComparison, metric: &str) -> Option<f64> {
    row.metrics
        .iter()
        .find(|candidate| candidate.metric == metric)
        .and_then(|metric| metric.candidate)
}

fn format_metric(value: f64) -> String {
    if value.abs() >= 1_000_000.0 {
        format!("{:.3} ms", value / 1_000_000.0)
    } else if value.abs() >= 1_000.0 {
        format!("{:.2} us", value / 1_000.0)
    } else {
        format!("{value:.2}")
    }
}

fn format_metric_for(metric: &str, value: f64) -> String {
    match metric {
        "throughput_ops_per_second" => format!("{value:.0}"),
        "allocations_per_operation" => format!("{value:.2}"),
        "budget_overruns_per_operation" => format!("{value:.4}"),
        _ => format_metric(value),
    }
}

fn format_latency(nanoseconds: u64) -> String {
    if nanoseconds >= 1_000_000 {
        format!("{:.3} ms", nanoseconds as f64 / 1_000_000.0)
    } else if nanoseconds >= 1_000 {
        format!("{:.2} us", nanoseconds as f64 / 1_000.0)
    } else {
        format!("{nanoseconds} ns")
    }
}

fn truncate(value: &str, maximum: usize) -> String {
    if value.len() <= maximum {
        value.to_owned()
    } else {
        format!("{}...", &value[..maximum.saturating_sub(3)])
    }
}

fn compact(value: &str, maximum: usize) -> String {
    truncate(
        &value.split_whitespace().collect::<Vec<_>>().join(" "),
        maximum,
    )
}

impl MetricStatus {
    fn as_str(self) -> &'static str {
        match self {
            Self::Improved => "improved",
            Self::Unchanged => "unchanged",
            Self::Regressed => "REGRESSED",
            Self::Insufficient => "insufficient",
        }
    }
}

impl ComparisonStatus {
    fn as_str(self) -> &'static str {
        match self {
            Self::Improved => "improved",
            Self::Unchanged => "unchanged",
            Self::Regressed => "REGRESSED",
            Self::New => "new",
            Self::Missing => "missing",
            Self::Incompatible => "incompatible",
            Self::Insufficient => "insufficient",
            Self::Failed => "FAILED",
            Self::Unsupported => "unsupported",
        }
    }
}

impl CheckpointStatus {
    fn as_str(self) -> &'static str {
        match self {
            Self::Measured => "measured",
            Self::Unsupported => "unsupported",
            Self::Failed => "failed",
        }
    }
}

impl ResultStatus {
    fn as_str(self) -> &'static str {
        match self {
            Self::Passed => "passed",
            Self::Failed => "FAILED",
        }
    }
}

/**
 * Render one orchestration outcome.
 */
pub fn render_outcome(outcome: &OrchestrationOutcome) -> String {
    let mut output = render_run(&outcome.run);
    if outcome.working_tree_used {
        let _ = writeln!(
            output,
            "\nWORKTREE checkpoint includes uncommitted changes and is not a trusted baseline."
        );
    }
    output
}
