use std::fmt::Write as _;

use super::model::BenchmarkReport;
use crate::metric::MetricUnit;

pub(super) fn render_markdown(report: &BenchmarkReport) -> String {
    let mut output = String::new();
    let _ = writeln!(output, "# {}", escape_markdown(&report.benchmark.title));
    let _ = writeln!(output);
    let _ = writeln!(
        output,
        "**Benchmark:** `{}`  ",
        report.benchmark.benchmark_id
    );
    let _ = writeln!(
        output,
        "**Status:** {}",
        if report.validity.valid {
            "Valid"
        } else {
            "Invalid"
        }
    );
    if !report.validity.reasons.is_empty() {
        for reason in &report.validity.reasons {
            let _ = writeln!(output, "- Invalid reason: {}", escape_markdown(reason));
        }
    }
    let _ = writeln!(output, "**Timestamp:** `{}`  ", report.created_at);
    let _ = writeln!(output, "**Run:** `{}`  ", report.report_id);
    let _ = writeln!(
        output,
        "**Implementation:** `{}` version {} / benchmark version {}  ",
        report.benchmark.implementation_path,
        report.benchmark.implementation_version,
        report.benchmark.benchmark_version
    );
    let _ = writeln!(
        output,
        "**Methodology version:** {}  ",
        report.methodology.methodology_version
    );
    let _ = writeln!(
        output,
        "**Description:** {}",
        escape_markdown(&report.benchmark.description)
    );
    let _ = writeln!(output);

    let _ = writeln!(output, "## Source and checkpoints\n");
    let _ = writeln!(
        output,
        "- Repository: `{}`",
        escape_markdown(&report.source.repository_root)
    );
    let _ = writeln!(
        output,
        "- Implementation commit: `{}`",
        report
            .source
            .implementation_commit
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Implementation source clean: {}",
        !report.source.implementation_dirty
    );
    let _ = writeln!(
        output,
        "- Definition fingerprint: `{}`",
        report.source.definition_fingerprint
    );
    let _ = writeln!(
        output,
        "- Implementation fingerprint: `{}`",
        report.source.implementation_fingerprint
    );
    let _ = writeln!(
        output,
        "- Definition path: `{}`; workload fingerprint: `{}`",
        report
            .source
            .definition_path
            .as_deref()
            .unwrap_or("unavailable"),
        report.source.workload_fingerprint
    );
    if let Some(toolkit) = &report.toolkit {
        let _ = writeln!(
            output,
            "- Toolkit: `{}` {} commit `{}` fingerprint `{}` (clean: {})",
            toolkit.name,
            toolkit.version,
            toolkit.commit.as_deref().unwrap_or("unavailable"),
            toolkit.fingerprint,
            !toolkit.dirty
        );
        let _ = writeln!(
            output,
            "- Methodology fingerprint: `{}`",
            toolkit.methodology_fingerprint
        );
    }
    if !report.source.implementation_dirty_paths.is_empty() {
        let _ = writeln!(
            output,
            "- Dirty paths: `{}`",
            report.source.implementation_dirty_paths.join("`, `")
        );
    }
    let _ = writeln!(output);
    let _ = writeln!(
        output,
        "| Checkpoint | Git reference | Resolved commit | Status | Source | Runner time | Error |"
    );
    let _ = writeln!(output, "| --- | --- | --- | --- | --- | ---: | --- |");
    for checkpoint in &report.checkpoints {
        let _ = writeln!(
            output,
            "| {} | `{}` | `{}` | {} | {} | {} | {} |",
            escape_markdown(&checkpoint.name),
            escape_markdown(&checkpoint.git_reference),
            checkpoint
                .resolved_commit
                .as_deref()
                .unwrap_or("unavailable"),
            checkpoint.status.as_str(),
            if checkpoint.source_clean {
                "clean"
            } else {
                "dirty"
            },
            checkpoint
                .runner_duration_ns
                .map(|value| format_duration_ns(value as f64))
                .unwrap_or_else(|| "—".to_owned()),
            checkpoint
                .error
                .as_ref()
                .map(|error| escape_markdown(&truncate(&error.message, 180)))
                .unwrap_or_else(|| "—".to_owned())
        );
    }
    let _ = writeln!(output);

    let _ = writeln!(output, "## Environment and build\n");
    let environment = &report.execution.environment;
    let _ = writeln!(
        output,
        "- Environment identifier: `{}`",
        report.execution.environment_id
    );
    let _ = writeln!(
        output,
        "- OS: `{}` {}",
        environment.os.as_deref().unwrap_or("unavailable"),
        environment.os_version.as_deref().unwrap_or("")
    );
    let _ = writeln!(
        output,
        "- Architecture: `{}`",
        environment.architecture.as_deref().unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- CPU: `{}` ({:?} logical processors, {:?} physical cores)",
        environment.cpu_model.as_deref().unwrap_or("unavailable"),
        environment.logical_processors,
        environment.physical_cores
    );
    let _ = writeln!(
        output,
        "- CPU frequency: `{} MHz`; maximum `{} MHz`; governor `{}`; affinity `{}`",
        environment
            .cpu_frequency_mhz
            .map(|value| value.to_string())
            .unwrap_or_else(|| "unavailable".to_owned()),
        environment
            .cpu_max_frequency_mhz
            .map(|value| value.to_string())
            .unwrap_or_else(|| "unavailable".to_owned()),
        environment.cpu_governor.as_deref().unwrap_or("unavailable"),
        environment.cpu_affinity.as_deref().unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- CPU extensions: `{}`",
        environment
            .cpu_extensions
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- System load average: `{}`; kernel: `{}`",
        environment
            .system_load_average
            .as_deref()
            .unwrap_or("unavailable"),
        environment
            .kernel_version
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Memory: `{}`",
        environment
            .available_memory_bytes
            .map(|value| format!("{value} B"))
            .unwrap_or_else(|| "unavailable".to_owned())
    );
    let _ = writeln!(
        output,
        "- Rust: `{}` host `{}`",
        report
            .build
            .rustc_version
            .as_deref()
            .unwrap_or("unavailable"),
        report.build.rustc_host.as_deref().unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Cargo: `{}`",
        report
            .build
            .cargo_version
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Target triple: `{}`",
        report
            .build
            .target_triple
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(output, "- Profile: `{}`", report.build.cargo_profile);
    let _ = writeln!(
        output,
        "- Optimization level: `{}`",
        report
            .build
            .optimization_level
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Debug info: `{}`, debug assertions: `{}`",
        report.build.debug_info.as_deref().unwrap_or("unavailable"),
        report
            .build
            .debug_assertions
            .map(|value| value.to_string())
            .unwrap_or_else(|| "unavailable".to_owned())
    );
    let _ = writeln!(
        output,
        "- LTO: `{}`",
        report.build.lto.as_deref().unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Codegen units: `{}`",
        report
            .build
            .codegen_units
            .map(|value| value.to_string())
            .unwrap_or_else(|| "unavailable".to_owned())
    );
    let _ = writeln!(
        output,
        "- Panic strategy: `{}`",
        report
            .build
            .panic_strategy
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Features: `{}`",
        if report.build.features.is_empty() {
            "none".to_owned()
        } else {
            report.build.features.join(",")
        }
    );
    let _ = writeln!(
        output,
        "- RUSTFLAGS: `{}`",
        report.build.rustflags.as_deref().unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Target features: `{}`",
        report
            .build
            .target_features
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Target CPU: `{}`; RUSTFLAGS source: `{}`; rustup toolchain: `{}`",
        report.build.target_cpu.as_deref().unwrap_or("unavailable"),
        report
            .build
            .rustflags_source
            .as_deref()
            .unwrap_or("unavailable"),
        report
            .build
            .rustup_toolchain
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Dependency fingerprint: `{}`",
        report
            .build
            .dependency_fingerprint
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Cargo config fingerprint: `{}`",
        report
            .build
            .cargo_config_fingerprint
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Lockfile fingerprint: `{}`",
        report
            .build
            .lockfile_fingerprint
            .as_deref()
            .unwrap_or("unavailable")
    );
    if !report.build.build_command.is_empty() {
        let _ = writeln!(
            output,
            "- Build command: `{}`",
            report.build.build_command.join(" ")
        );
    }
    let _ = writeln!(output);

    let _ = writeln!(output, "## Methodology\n");
    let _ = writeln!(
        output,
        "- Toolkit: `{}`",
        report.methodology.toolkit_version
    );
    let _ = writeln!(
        output,
        "- Protocol version: {}",
        report.methodology.protocol_version
    );
    let _ = writeln!(output, "- Timer: {}", report.methodology.timer);
    let _ = writeln!(output, "- Sampling: {}", report.methodology.sample_policy);
    let _ = writeln!(
        output,
        "- Adaptive sampling: {}",
        report.methodology.adaptive_sampling_policy
    );
    let _ = writeln!(
        output,
        "- Percentiles: {}",
        report.methodology.percentile_policy
    );
    let _ = writeln!(
        output,
        "- Allocation instrumentation: {}",
        report.methodology.allocation_policy
    );
    let _ = writeln!(
        output,
        "- Comparability: {}",
        report.methodology.comparability_policy
    );
    let _ = writeln!(
        output,
        "- Execution: {} ({} worker process launches)",
        if report.execution.sequential {
            "sequential"
        } else {
            "concurrent"
        },
        report.execution.runner_processes
    );
    let _ = writeln!(
        output,
        "- Profile: `{}`; modes: `{}`",
        report.execution.profile,
        report
            .execution
            .modes
            .iter()
            .map(|mode| mode.as_str())
            .collect::<Vec<_>>()
            .join(",")
    );
    let _ = writeln!(
        output,
        "- Settings: warmup={}, iterations={}, repetitions={}, batch_size={}, seed={}, max_samples={}, sampling_budget_ms={}, relative_sample_error={:.3}",
        report.execution.settings.warmup_operations,
        report.execution.settings.iterations,
        report.execution.settings.repetitions,
        report.execution.settings.batch_size,
        report.execution.settings.seed,
        report.execution.settings.max_samples,
        report.execution.settings.sampling_budget_ns / 1_000_000,
        report.execution.settings.relative_sample_error
    );
    if !report.execution.checkpoint_order.is_empty() {
        let _ = writeln!(
            output,
            "- Execution order: {}",
            report.execution.checkpoint_order.join(" -> ")
        );
    }
    if report.execution.order_balanced {
        let _ = writeln!(
            output,
            "- Order-bias mitigation: sequential forward and reverse passes; per-repetition timing observations merged exactly"
        );
    }
    if let Some(calibration) = &report.methodology.calibration {
        let _ = writeln!(
            output,
            "- Timer calibration metadata (never subtracted from samples): now overhead {:.2} ns, resolution {} ns, black_box {:.2} ns",
            calibration.now_overhead_ns,
            calibration.instant_resolution_ns,
            calibration.black_box_overhead_ns
        );
    }
    if report.execution.parameters.iter().next().is_some() {
        let _ = writeln!(
            output,
            "- Parameters: {}",
            report
                .execution
                .parameters
                .iter()
                .map(|(name, value)| format!("{name}={value:?}"))
                .collect::<Vec<_>>()
                .join(", ")
        );
    }
    let _ = writeln!(output);

    let _ = writeln!(output, "## Results\n");
    for checkpoint in &report.checkpoints {
        let _ = writeln!(
            output,
            "### {} (`{}`)\n",
            escape_markdown(&checkpoint.name),
            checkpoint
                .resolved_commit
                .as_deref()
                .unwrap_or("unavailable")
        );
        if let Some(description) = &checkpoint.description {
            let _ = writeln!(output, "{}\n", escape_markdown(description));
        }
        if let Some(build) = &checkpoint.build {
            let _ = writeln!(
                output,
                "- Build: rustc `{}` ({}), profile `{}`, optimization `{}`, LTO `{}`, features `{}`, lockfile `{}`",
                build.rustc_version.as_deref().unwrap_or("unavailable"),
                build.rustc_host.as_deref().unwrap_or("unavailable"),
                build.cargo_profile,
                build.optimization_level.as_deref().unwrap_or("unavailable"),
                build.lto.as_deref().unwrap_or("unavailable"),
                if build.features.is_empty() {
                    "none".to_owned()
                } else {
                    build.features.join(",")
                },
                build
                    .lockfile_fingerprint
                    .as_deref()
                    .unwrap_or("unavailable")
            );
            if !build.build_command.is_empty() {
                let _ = writeln!(
                    output,
                    "- Build command: `{}`",
                    build.build_command.join(" ")
                );
            }
            let _ = writeln!(output);
        }
        if checkpoint.metrics.is_empty() {
            let _ = writeln!(
                output,
                "No metric values were recorded for this checkpoint.\n"
            );
            continue;
        }
        let _ = writeln!(
            output,
            "| Metric | Value | Unit | Direction | Mode | Samples | Median | Min | Max |"
        );
        let _ = writeln!(
            output,
            "| --- | ---: | --- | --- | --- | ---: | ---: | ---: | ---: |"
        );
        for metric in &checkpoint.metrics {
            let definition = &metric.definition;
            let _ = writeln!(
                output,
                "| {} | {} | {} | {} | {} | {} | {} | {} | {} |",
                escape_markdown(&definition.name),
                format_value(metric.summary.value, &definition.unit),
                escape_markdown(definition.unit.symbol()),
                direction_label(definition.direction),
                definition.comparability.mode.as_str(),
                metric.summary.sample_count,
                format_value(metric.summary.median, &definition.unit),
                format_value(metric.summary.minimum, &definition.unit),
                format_value(metric.summary.maximum, &definition.unit)
            );
        }
        let _ = writeln!(output);
        for metric in &checkpoint.metrics {
            if let Some(sampling) = &metric.sampling {
                let _ = writeln!(
                    output,
                    "- Adaptive sampling for `{}`: min={}, max={}, taken={}, relative_error={}, target={:.3}, elapsed={}, stop={:?}",
                    metric.definition.id,
                    sampling.min_samples,
                    sampling.max_samples,
                    sampling.samples_taken,
                    sampling
                        .relative_standard_error
                        .map(|value| format!("{:.3}", value))
                        .unwrap_or_else(|| "unavailable".to_owned()),
                    sampling.target_relative_standard_error,
                    format_duration_ns(sampling.elapsed_ns as f64),
                    sampling.stop_reason
                );
            }
        }
        for note in &checkpoint.notes {
            let _ = writeln!(output, "- Note: {}", escape_markdown(note));
        }
        for (key, value) in &checkpoint.details {
            let _ = writeln!(
                output,
                "- `{}`: {}",
                escape_markdown(key),
                escape_markdown(value)
            );
        }
        if !checkpoint.notes.is_empty() || !checkpoint.details.is_empty() {
            let _ = writeln!(output);
        }
    }

    let _ = writeln!(output, "## Comparisons\n");
    if report.comparisons.is_empty() {
        let _ = writeln!(output, "No checkpoint comparisons were requested.\n");
    }
    for comparison in &report.comparisons {
        let _ = writeln!(
            output,
            "### {} -> {} ({})\n",
            escape_markdown(&comparison.baseline_checkpoint),
            escape_markdown(&comparison.candidate_checkpoint),
            comparison.kind.as_str()
        );
        let _ = writeln!(output, "**Overall:** {}", comparison.status.as_str());
        if let Some(error) = &comparison.error {
            let _ = writeln!(output, "\n**Issue:** {}", escape_markdown(error));
        }
        if !comparison.metrics.is_empty() {
            let _ = writeln!(
                output,
                "\n| Metric | Baseline | Candidate | Delta | Delta % | Tolerance | Result | Explanation |"
            );
            let _ = writeln!(
                output,
                "| --- | ---: | ---: | ---: | ---: | --- | --- | --- |"
            );
            for metric in &comparison.metrics {
                let unit = &metric.unit;
                let baseline = metric
                    .baseline
                    .as_ref()
                    .map(|summary| format_value(summary.value, unit))
                    .unwrap_or_else(|| "—".to_owned());
                let candidate = metric
                    .candidate
                    .as_ref()
                    .map(|summary| format_value(summary.value, unit))
                    .unwrap_or_else(|| "—".to_owned());
                let delta = metric
                    .absolute_difference
                    .map(|value| format_signed(value, unit))
                    .unwrap_or_else(|| "—".to_owned());
                let percent = metric
                    .percent_difference
                    .map(|value| format!("{value:+.2}%"))
                    .unwrap_or_else(|| {
                        if metric
                            .baseline
                            .as_ref()
                            .is_some_and(|baseline| baseline.value == 0.0)
                            && metric.candidate.is_some()
                        {
                            "— (zero baseline)".to_owned()
                        } else {
                            "—".to_owned()
                        }
                    });
                let tolerance = format!(
                    "abs {} / rel {:.2}% / z {:.2}",
                    format_value(metric.tolerance.absolute, unit),
                    metric.tolerance.relative * 100.0,
                    metric.tolerance.confidence_multiplier
                );
                let _ = writeln!(
                    output,
                    "| {} | {} | {} | {} | {} | {} | {} | {} |",
                    escape_markdown(&metric.name),
                    baseline,
                    candidate,
                    delta,
                    percent,
                    escape_markdown(&tolerance),
                    metric.status.as_str(),
                    escape_markdown(metric.explanation.as_deref().unwrap_or("—"))
                );
            }
            let summary = &comparison.summary;
            let _ = writeln!(output);
            let _ = writeln!(
                output,
                "Summary: {} improved, {} regressed, {} unchanged, {} inconclusive, {} not comparable, {} unavailable, {} informational.",
                summary.improved,
                summary.regressed,
                summary.unchanged,
                summary.inconclusive,
                summary.not_comparable,
                summary.unavailable,
                summary.informational
            );
        }
        let _ = writeln!(output);
    }

    let _ = writeln!(output, "## Errors and incompatibilities\n");
    if report.errors.is_empty() && report.validity.valid {
        let _ = writeln!(output, "None.\n");
    } else {
        for reason in &report.validity.reasons {
            let _ = writeln!(output, "- Invalid result: {}", escape_markdown(reason));
        }
        for error in &report.errors {
            let _ = writeln!(
                output,
                "- {}: {} — {}",
                error.checkpoint.as_deref().unwrap_or("report"),
                error.kind.as_str(),
                escape_markdown(&error.message)
            );
            if let Some(diagnostics) = &error.diagnostics {
                let _ = writeln!(output, "  Diagnostics: {}", escape_markdown(diagnostics));
            }
        }
        let _ = writeln!(output);
    }

    let _ = writeln!(output, "## Replay\n");
    if let Some(reproducibility) = &report.replay.reproducibility {
        let _ = writeln!(
            output,
            "- Replay status: `{}` (original: `{}`)",
            reproducibility.status.as_str(),
            reproducibility.original_report
        );
        for reason in &reproducibility.reasons {
            let _ = writeln!(output, "- Replay note: {}", escape_markdown(reason));
        }
        for mismatch in &reproducibility.environment_mismatches {
            let _ = writeln!(
                output,
                "- Environment difference: {}",
                escape_markdown(mismatch)
            );
        }
        for warning in &reproducibility.environment_warnings {
            let _ = writeln!(
                output,
                "- Environment advisory: {}",
                escape_markdown(warning)
            );
        }
    }
    let _ = writeln!(
        output,
        "Command: `{}`",
        escape_markdown(&report.replay.command)
    );
    let _ = writeln!(
        output,
        "- Original checkpoints: {}",
        report
            .replay
            .checkpoints
            .iter()
            .map(|checkpoint| format!(
                "{} (`{}`)",
                checkpoint.name,
                checkpoint
                    .resolved_commit
                    .as_deref()
                    .unwrap_or("unresolved")
            ))
            .collect::<Vec<_>>()
            .join(", ")
    );
    let _ = writeln!(
        output,
        "- Implementation fingerprint: `{}` (source clean: {})",
        report.replay.implementation_fingerprint, !report.replay.implementation_dirty
    );
    let _ = writeln!(
        output,
        "- Definition path: `{}`; workload fingerprint: `{}`",
        report
            .replay
            .definition_path
            .as_deref()
            .unwrap_or("unavailable"),
        report.replay.workload_fingerprint
    );
    let _ = writeln!(
        output,
        "- Toolkit commit: `{}`; toolkit fingerprint: `{}`",
        report
            .replay
            .toolkit_commit
            .as_deref()
            .unwrap_or("unavailable"),
        report
            .replay
            .toolkit_fingerprint
            .as_deref()
            .unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Rust: `{}`; Cargo: `{}`; target: `{}`; profile: `{}`",
        report
            .replay
            .rustc_version
            .as_deref()
            .unwrap_or("unavailable"),
        report
            .replay
            .cargo_version
            .as_deref()
            .unwrap_or("unavailable"),
        report
            .replay
            .target_triple
            .as_deref()
            .unwrap_or("unavailable"),
        report.replay.cargo_profile
    );
    let _ = writeln!(
        output,
        "- Features: `{}`; RUSTFLAGS: `{}`",
        if report.replay.features.is_empty() {
            "none".to_owned()
        } else {
            report.replay.features.join(",")
        },
        report.replay.rustflags.as_deref().unwrap_or("unavailable")
    );
    let _ = writeln!(
        output,
        "- Settings: warmup={}, iterations={}, repetitions={}, batch_size={}, seed={}, max_samples={}, sampling_budget_ms={}, relative_sample_error={:.3}",
        report.replay.settings.warmup_operations,
        report.replay.settings.iterations,
        report.replay.settings.repetitions,
        report.replay.settings.batch_size,
        report.replay.settings.seed,
        report.replay.settings.max_samples,
        report.replay.settings.sampling_budget_ns / 1_000_000,
        report.replay.settings.relative_sample_error
    );
    let _ = writeln!(output);
    output
}

fn direction_label(direction: crate::metric::MetricDirection) -> &'static str {
    match direction {
        crate::metric::MetricDirection::LowerIsBetter => "lower is better",
        crate::metric::MetricDirection::HigherIsBetter => "higher is better",
        crate::metric::MetricDirection::Neutral => "informational",
    }
}

fn format_value(value: f64, unit: &MetricUnit) -> String {
    match unit {
        MetricUnit::Nanoseconds => format_duration_ns(value.max(0.0)),
        MetricUnit::Microseconds => format!("{:.2} us", value),
        MetricUnit::Milliseconds => format!("{:.3} ms", value),
        MetricUnit::Seconds => format!("{:.4} s", value),
        MetricUnit::Bytes => format_quantity(value, "B"),
        MetricUnit::Count => format_quantity(value, ""),
        MetricUnit::OperationsPerSecond => format!("{:.2} ops/s", value),
        MetricUnit::BytesPerSecond => format!("{:.2} B/s", value),
        MetricUnit::Ratio => format!("{:.4}", value),
        MetricUnit::Percent => format!("{:.2}%", value),
        MetricUnit::Custom(symbol) => format_quantity(value, symbol),
    }
}

fn format_signed(value: f64, unit: &MetricUnit) -> String {
    let formatted = format_value(value.abs(), unit);
    if value < 0.0 {
        format!("-{formatted}")
    } else {
        format!("+{formatted}")
    }
}

fn format_quantity(value: f64, suffix: &str) -> String {
    let number = if (value - value.round()).abs() < 1e-9 {
        format!("{:.0}", value)
    } else {
        format!("{value:.2}")
    };
    if suffix.is_empty() {
        number
    } else {
        format!("{number} {suffix}")
    }
}

fn format_duration_ns(value: f64) -> String {
    if value >= 1_000_000_000.0 {
        format!("{:.3} s", value / 1_000_000_000.0)
    } else if value >= 1_000_000.0 {
        format!("{:.3} ms", value / 1_000_000.0)
    } else if value >= 1_000.0 {
        format!("{:.2} us", value / 1_000.0)
    } else {
        format!("{value:.1} ns")
    }
}

fn escape_markdown(value: &str) -> String {
    value
        .replace('|', "\\|")
        .replace('\n', " ")
        .replace('\r', "")
}

fn truncate(value: &str, max: usize) -> String {
    if value.len() <= max {
        value.to_owned()
    } else {
        format!("{}...", &value[..max.saturating_sub(3)])
    }
}

pub(super) fn filename_timestamp(timestamp: &str) -> String {
    timestamp
        .trim()
        .replace(':', "-")
        .trim_end_matches('Z')
        .to_owned()
        + "Z"
}
