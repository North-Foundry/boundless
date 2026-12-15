//! Agent-oriented CLI for crate-owned `.blb` benchmarks, history, and replay.

use std::fs;
use std::path::{Path, PathBuf};

use crate::blb::{self, BlbDefinition};
use crate::cli::{
    CliError, EXIT_INCOMPATIBLE, EXIT_INVALID, EXIT_OK, EXIT_REGRESSION, ParsedArguments,
};
use crate::config::{BenchmarkConfig, PolicyMode, Profile};
use crate::environment::Environment;
use crate::external::ResultStatus;
use crate::external_runner::{self, BlbRunOptions, BlbSelection};
use crate::git::GitRepository;
use crate::history::{BenchmarkHistory, render_history};
use crate::metadata::{BuildMetadata, normalize_environment};
use crate::metric::{MetricMode, MetricStatus};
use crate::replay::{self, ReplayOptions};
use crate::report::{BenchmarkReport, ReplayStatus, ReportCheckpointStatus};

/// List crate-owned `.blb` benchmarks.
pub(crate) fn run_list(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    parsed.allowed(&["json", "config", "profile", "crate", "benchmark"])?;
    let repository =
        GitRepository::discover(current_dir).map_err(|error| CliError::usage(error.to_string()))?;
    let crate_filter = parsed.value("crate");
    let benchmark_filter = parsed.value("benchmark");
    let roots = discovery_roots(parsed, current_dir);
    let mut blb_definitions = blb::discover(&roots, repository.root()).unwrap_or_default();
    blb_definitions.retain(|definition| {
        crate_filter.is_none_or(|name| definition.crate_name == name)
            && benchmark_filter.is_none_or(|name| {
                definition.benchmark_name == name || definition.benchmark_id == name
            })
    });

    if parsed.flag("json") {
        let mut entries = Vec::new();
        for definition in &blb_definitions {
            entries.push(serde_json::json!({
                "crate": definition.crate_name,
                "benchmark": definition.benchmark_name,
                "benchmark_id": definition.benchmark_id,
                "benchmark_version": definition.benchmark_version,
                "title": definition.title,
                "description": definition.description,
                "file": definition.display_path,
                "implementation": definition.implementation_path,
                "target": definition.target_name,
                "logs": definition.logs_dir,
                "parameters": definition.parameters,
                "checkpoints": definition.checkpoints_with_head(),
            }));
        }
        println!(
            "{}",
            serde_json::to_string_pretty(&entries)
                .map_err(|error| CliError::execution(error.to_string()))?
        );
    } else {
        for definition in &blb_definitions {
            println!(
                "  {} — {}\n    crate: {}  target: {}  implementation: {}\n    checkpoints: {}",
                definition.benchmark_id,
                definition.title,
                definition.crate_name,
                definition.target_name,
                definition.implementation_path.display(),
                definition
                    .checkpoints_with_head()
                    .iter()
                    .map(|checkpoint| checkpoint.name.clone())
                    .collect::<Vec<_>>()
                    .join(", ")
            );
        }
        println!("\n{} .blb benchmark(s)", blb_definitions.len());
    }
    Ok(EXIT_OK)
}

/// Execute current, named, or all-checkpoint runs for `.blb` benchmarks.
pub(crate) fn run_run(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    parsed.allowed(&[
        "crate",
        "benchmark",
        "all",
        "profile",
        "config",
        "mode",
        "filter",
        "tick_us",
        "budget_us",
        "iterations",
        "repetitions",
        "warmup",
        "max_samples",
        "sampling_budget_ms",
        "relative_sample_error",
        "batch_size",
        "seed",
        "max_duration_ms",
        "timeout_ms",
        "environment",
        "policy",
        "output",
        "markdown",
        "no_save",
        "checkpoints",
        "head_only",
        "worktree",
        "checkpoint",
        "ref",
        "json",
    ])?;
    let repository =
        GitRepository::discover(current_dir).map_err(|error| CliError::usage(error.to_string()))?;
    let definitions = select_definitions(parsed, current_dir, &repository, true)?;
    if definitions.is_empty() {
        return Err(CliError::usage("no .blb benchmarks matched"));
    }
    let config = build_config(parsed, current_dir)?;
    let selection = selection_from(parsed)?;
    let modes = modes_from(parsed)?;
    let timeout_ms = parsed.number("timeout_ms")?;
    let save_logs = !parsed.flag("no_save");
    let options = BlbRunOptions {
        repository_root: repository.root().to_path_buf(),
        profile: config.profile,
        config: config.clone(),
        selection,
        modes_override: modes,
        timeout_ms_override: timeout_ms,
        save_logs,
        original_command: std::env::args().collect(),
        env_overrides: Vec::new(),
        replay: None,
        parameters_override: None,
        settings_override: None,
        source_override: None,
        pairwise_override: None,
    };
    let mut outcomes = Vec::new();
    let mut exit_code = EXIT_OK;
    for definition in &definitions {
        let outcome = external_runner::run_benchmark(&options, definition)
            .map_err(|error| CliError::execution(error.to_string()))?;
        exit_code = combine_run_exit(exit_code, &outcome.report, &config);
        outcomes.push(outcome);
    }
    emit_outcomes(parsed, current_dir, &outcomes, "run")?;
    Ok(exit_code)
}

/// Execute a historical/pairwise comparison for `.blb` benchmarks.
pub(crate) fn run_compare(
    parsed: &ParsedArguments,
    current_dir: &Path,
    check: bool,
) -> Result<i32, CliError> {
    parsed.allowed(&[
        "crate",
        "benchmark",
        "from",
        "to",
        "profile",
        "config",
        "mode",
        "filter",
        "tick_us",
        "budget_us",
        "iterations",
        "repetitions",
        "warmup",
        "max_samples",
        "sampling_budget_ms",
        "relative_sample_error",
        "batch_size",
        "seed",
        "max_duration_ms",
        "timeout_ms",
        "environment",
        "policy",
        "output",
        "markdown",
        "no_save",
        "json",
    ])?;
    let baseline = parsed
        .required("from")
        .map_err(|_| CliError::usage("compare requires --from <checkpoint|first|last|git-ref>"))?
        .to_owned();
    let candidate = parsed
        .required("to")
        .map_err(|_| CliError::usage("compare requires --to <checkpoint|first|last|HEAD|git-ref>"))?
        .to_owned();
    let repository =
        GitRepository::discover(current_dir).map_err(|error| CliError::usage(error.to_string()))?;
    let definitions = select_definitions(parsed, current_dir, &repository, false)?;
    if definitions.is_empty() {
        return Err(CliError::usage("no .blb benchmarks matched"));
    }
    let mut config = build_config(parsed, current_dir)?;
    if check {
        config.policy = PolicyMode::Strict;
    }
    let options = BlbRunOptions {
        repository_root: repository.root().to_path_buf(),
        profile: config.profile,
        config: config.clone(),
        selection: BlbSelection::Revisions {
            baseline,
            candidate,
        },
        modes_override: modes_from(parsed)?,
        timeout_ms_override: parsed.number("timeout_ms")?,
        save_logs: !parsed.flag("no_save"),
        original_command: std::env::args().collect(),
        env_overrides: Vec::new(),
        replay: None,
        parameters_override: None,
        settings_override: None,
        source_override: None,
        pairwise_override: None,
    };
    let mut outcomes = Vec::new();
    let mut exit_code = EXIT_OK;
    for definition in &definitions {
        let outcome = external_runner::run_benchmark(&options, definition)
            .map_err(|error| CliError::execution(error.to_string()))?;
        exit_code = combine_compare_exit(exit_code, &outcome.report, &config, check);
        outcomes.push(outcome);
    }
    emit_outcomes(parsed, current_dir, &outcomes, "compare")?;
    Ok(exit_code)
}

/// Show persisted historical reports and official baseline candidates.
pub(crate) fn run_history(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    parsed.allowed(&[
        "crate",
        "benchmark",
        "json",
        "environment",
        "profile",
        "config",
    ])?;
    let repository =
        GitRepository::discover(current_dir).map_err(|error| CliError::usage(error.to_string()))?;
    let definitions = select_definitions(parsed, current_dir, &repository, false)?;
    if definitions.is_empty() {
        return Err(CliError::usage("no .blb benchmarks matched"));
    }
    let base_config = build_config(parsed, current_dir)
        .unwrap_or_else(|_| BenchmarkConfig::for_profile(Profile::Standard));
    let mut environment = Environment::collect(&base_config.environment_id)
        .map_err(|error| CliError::usage(error.to_string()))?;
    let build = BuildMetadata::expected_benchmark_build(repository.root(), repository.root());
    normalize_environment(&mut environment, &build);
    let mut entries = Vec::new();
    for definition in &definitions {
        let modes = modes_from(parsed)?
            .or_else(|| definition.measurement.modes.clone())
            .unwrap_or_else(|| {
                vec![
                    MetricMode::Latency,
                    MetricMode::Throughput,
                    MetricMode::Allocations,
                    MetricMode::Memory,
                ]
            });
        let fingerprint = definition.implementation_fingerprint().ok();
        let history = BenchmarkHistory::load(&definition.logs_dir)
            .map_err(|error| CliError::execution(error.to_string()))?;
        let config = if parsed.value("profile").is_some() || parsed.value("config").is_some() {
            base_config.clone()
        } else if let Some(report) = history
            .last_official()
            .and_then(|entry| entry.report.as_ref())
        {
            config_for_saved_report(report, &base_config)
        } else {
            base_config.clone()
        };
        if parsed.flag("json") {
            let first = history.first_official().map(|entry| {
                serde_json::json!({
                    "base_name": entry.base_name,
                    "timestamp": entry.timestamp,
                    "commits": entry.commits(),
                    "markdown": entry.markdown_path,
                    "json": entry.json_path,
                })
            });
            let last = history.last_official().map(|entry| {
                serde_json::json!({
                    "base_name": entry.base_name,
                    "timestamp": entry.timestamp,
                    "commits": entry.commits(),
                    "markdown": entry.markdown_path,
                    "json": entry.json_path,
                })
            });
            let latest_compatible = history
                .latest_compatible_in_context(
                    &environment,
                    Some(&build),
                    definition,
                    fingerprint.as_deref(),
                    &config,
                    &modes,
                )
                .map(|entry| entry.base_name.clone());
            entries.push(serde_json::json!({
                "benchmark_id": definition.benchmark_id,
                "crate": definition.crate_name,
                "benchmark": definition.benchmark_name,
                "logs": definition.logs_dir,
                "entries": history.summaries(),
                "first_official": first,
                "last_official": last,
                "latest_compatible_official": latest_compatible,
                "issues": history.issues,
            }));
        } else {
            print!("{}", render_history(&history, &definition.benchmark_id));
            if let Some(entry) = history.latest_compatible_in_context(
                &environment,
                Some(&build),
                definition,
                fingerprint.as_deref(),
                &config,
                &modes,
            ) {
                println!("latest compatible official: {}", entry.base_name);
            } else {
                println!(
                    "latest compatible official: none (environment/build/methodology differs or no official log)"
                );
            }
            println!();
        }
    }
    if parsed.flag("json") {
        println!(
            "{}",
            serde_json::to_string_pretty(&entries)
                .map_err(|error| CliError::execution(error.to_string()))?
        );
    }
    Ok(EXIT_OK)
}

/// Show automatic baseline selection derived from official logs.
pub(crate) fn run_baseline(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    let Some(subcommand) = parsed.positionals.get(1).map(String::as_str) else {
        return Err(CliError::usage(
            "baseline requires 'show' for .blb benchmarks",
        ));
    };
    if subcommand != "show" {
        return Err(CliError::usage(
            "baseline supports 'show'; .blb baselines are selected automatically from official logs",
        ));
    }
    let mut history_arguments = parsed.clone();
    if history_arguments.positionals.get(1).map(String::as_str) == Some("show") {
        history_arguments.positionals.remove(1);
    }
    run_history(&history_arguments, current_dir)
}

/// Replay a saved structured report.
pub(crate) fn run_replay(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    parsed.allowed(&[
        "json",
        "no_save",
        "output",
        "markdown",
        "allow_current_toolchain",
        "allow_changed_implementation",
        "timeout_ms",
    ])?;
    let report_arg = parsed
        .positionals
        .get(1)
        .ok_or_else(|| CliError::usage("replay requires a report path"))?;
    let report_path = resolve_path(report_arg, current_dir);
    let options = ReplayOptions {
        report_path,
        current_dir: current_dir.to_path_buf(),
        allow_current_toolchain: parsed.flag("allow_current_toolchain"),
        allow_changed_implementation: parsed.flag("allow_changed_implementation"),
        save_logs: !parsed.flag("no_save"),
        timeout_ms_override: parsed.number("timeout_ms")?,
        original_command: std::env::args().collect(),
    };
    let outcome = replay::execute_replay(&options).map_err(|error| CliError {
        message: error.to_string(),
        code: if matches!(error, replay::ReplayError::Io(_)) {
            crate::cli::EXIT_EXECUTION
        } else {
            EXIT_INCOMPATIBLE
        },
    })?;
    let reproducibility = &outcome.plan.reproducibility;
    let mut exit_code = if outcome.outcome.is_some() {
        EXIT_OK
    } else {
        EXIT_INCOMPATIBLE
    };
    if parsed.flag("json") {
        if let Some(run) = &outcome.outcome {
            println!(
                "{}",
                run.report
                    .to_json_pretty()
                    .map_err(|error| CliError::execution(error.to_string()))?
            );
        } else {
            println!(
                "{}",
                serde_json::to_string_pretty(&serde_json::json!({
                    "reproducibility": reproducibility,
                }))
                .map_err(|error| CliError::execution(error.to_string()))?
            );
        }
    } else {
        println!("Replay status: {}", reproducibility.status.as_str());
        for reason in &reproducibility.reasons {
            println!("- {reason}");
        }
        for mismatch in &reproducibility.environment_mismatches {
            println!("- Environment difference: {mismatch}");
        }
        for warning in &reproducibility.environment_warnings {
            println!("- Environment advisory: {warning}");
        }
        if let Some(run) = &outcome.outcome {
            println!();
            print!("{}", run.report.render_markdown());
        } else {
            println!("Replay was not executed because the configuration is not reproducible.");
        }
    }
    if let Some(run) = &outcome.outcome {
        write_extra_outputs(parsed, current_dir, &run.report)?;
        let config = &outcome.plan.run_options.config;
        exit_code = combine_run_exit(EXIT_OK, &run.report, config);
        if matches!(reproducibility.status, ReplayStatus::NotReproducible) {
            exit_code = EXIT_INCOMPATIBLE;
        }
    }
    Ok(exit_code)
}

fn select_definitions(
    parsed: &ParsedArguments,
    current_dir: &Path,
    repository: &GitRepository,
    allow_all: bool,
) -> Result<Vec<BlbDefinition>, CliError> {
    let crate_filter = parsed.value("crate");
    let benchmark_filter = parsed.value("benchmark");
    let roots = discovery_roots(parsed, current_dir);
    if !allow_all && crate_filter.is_none() && benchmark_filter.is_none() && roots.is_empty() {
        return Err(CliError::usage(
            "provide --crate <crate> and/or --benchmark <name>",
        ));
    }
    let mut definitions = blb::discover(&roots, repository.root())
        .map_err(|error| CliError::usage(error.to_string()))?;
    definitions.retain(|definition| {
        crate_filter.is_none_or(|name| definition.crate_name == name)
            && benchmark_filter.is_none_or(|name| {
                definition.benchmark_name == name || definition.benchmark_id == name
            })
    });
    if let Some(filter) = parsed.value("filter") {
        let lower = filter.to_ascii_lowercase();
        definitions.retain(|definition| {
            definition
                .benchmark_id
                .to_ascii_lowercase()
                .contains(&lower)
                || definition.title.to_ascii_lowercase().contains(&lower)
        });
    }
    Ok(definitions)
}

fn build_config(parsed: &ParsedArguments, current_dir: &Path) -> Result<BenchmarkConfig, CliError> {
    let profile = parsed
        .value("profile")
        .map(|value| {
            Profile::parse(value)
                .ok_or_else(|| CliError::usage(format!("unknown profile {value:?}")))
        })
        .transpose()?
        .unwrap_or(Profile::Standard);
    let mut config = match parsed.value("config") {
        Some(path) => BenchmarkConfig::load(resolve_path(path, current_dir), profile)
            .map_err(|error| CliError::usage(error.to_string()))?,
        None => BenchmarkConfig::for_profile(profile),
    };
    if let Some(value) = parsed.number("tick_us")? {
        config.logical_tick_ns = value
            .checked_mul(1_000)
            .ok_or_else(|| CliError::usage("tick_us overflows the nanosecond range"))?;
        config.explicit.insert("logical_tick_ns".to_owned());
    }
    if let Some(value) = parsed.number("budget_us")? {
        config.execution_budget_ns = value
            .checked_mul(1_000)
            .ok_or_else(|| CliError::usage("budget_us overflows"))?;
        config.explicit.insert("execution_budget_ns".to_owned());
    }
    if let Some(value) = parsed.number("iterations")? {
        config.iterations = value;
        config.explicit.insert("iterations".to_owned());
    }
    if let Some(value) = parsed.number("repetitions")? {
        config.repetitions =
            u32::try_from(value).map_err(|_| CliError::usage("repetitions is too large"))?;
        config.explicit.insert("repetitions".to_owned());
    }
    if let Some(value) = parsed.number("warmup")? {
        config.warmup_operations = value;
        config.explicit.insert("warmup_operations".to_owned());
    }
    if let Some(value) = parsed.number("max_samples")? {
        config.max_samples =
            u32::try_from(value).map_err(|_| CliError::usage("max_samples is too large"))?;
        config.explicit.insert("max_samples".to_owned());
    }
    if let Some(value) = parsed.number("sampling_budget_ms")? {
        config.sampling_budget_ns = value
            .checked_mul(1_000_000)
            .ok_or_else(|| CliError::usage("sampling_budget_ms overflows"))?;
        config.explicit.insert("sampling_budget_ns".to_owned());
    }
    if let Some(value) = parsed.value("relative_sample_error") {
        config.relative_sample_error = value.parse::<f64>().map_err(|_| {
            CliError::usage("--relative-sample-error requires a decimal fraction in (0, 1)")
        })?;
        config.explicit.insert("relative_sample_error".to_owned());
    }
    if let Some(value) = parsed.number("batch_size")? {
        config.batch_size = value;
        config.explicit.insert("batch_size".to_owned());
    }
    if let Some(value) = parsed.number("seed")? {
        config.seed = value;
        config.explicit.insert("seed".to_owned());
    }
    if let Some(value) = parsed.number("max_duration_ms")? {
        config.max_workload_duration_ns = value
            .checked_mul(1_000_000)
            .ok_or_else(|| CliError::usage("max_duration_ms overflows"))?;
        config
            .explicit
            .insert("max_workload_duration_ns".to_owned());
    }
    if let Some(value) = parsed.value("environment") {
        config.environment_id = value.to_owned();
    }
    if let Some(policy) = parsed.value("policy") {
        config.policy = PolicyMode::parse(policy)
            .ok_or_else(|| CliError::usage(format!("unknown policy {policy:?}")))?;
    }
    config
        .validate()
        .map_err(|error| CliError::usage(error.to_string()))?;
    Ok(config)
}

fn config_for_saved_report(report: &BenchmarkReport, base: &BenchmarkConfig) -> BenchmarkConfig {
    let profile = Profile::parse(&report.execution.profile).unwrap_or(base.profile);
    let mut config = BenchmarkConfig::for_profile(profile);
    let settings = &report.execution.settings;
    config.warmup_operations = settings.warmup_operations;
    config.iterations = settings.iterations;
    config.repetitions = settings.repetitions;
    config.batch_size = settings.batch_size;
    config.seed = settings.seed;
    config.logical_tick_ns = settings.logical_tick_ns;
    config.execution_budget_ns = settings.execution_budget_ns;
    config.max_workload_duration_ns = settings.max_workload_duration_ns;
    config.max_samples = settings.max_samples;
    config.sampling_budget_ns = settings.sampling_budget_ns;
    config.relative_sample_error = settings.relative_sample_error;
    config.environment_id = base.environment_id.clone();
    for key in [
        "warmup_operations",
        "iterations",
        "repetitions",
        "batch_size",
        "seed",
        "logical_tick_ns",
        "execution_budget_ns",
        "max_workload_duration_ns",
        "max_samples",
        "sampling_budget_ns",
        "relative_sample_error",
    ] {
        config.explicit.insert(key.to_owned());
    }
    config
}

fn modes_from(parsed: &ParsedArguments) -> Result<Option<Vec<MetricMode>>, CliError> {
    let values = parsed.values("mode");
    if values.is_empty() {
        return Ok(None);
    }
    let mut modes = Vec::new();
    for value in values {
        for token in value
            .split(',')
            .map(str::trim)
            .filter(|token| !token.is_empty())
        {
            let mode = MetricMode::parse(token)
                .ok_or_else(|| CliError::usage(format!("unknown measurement mode {token:?}")))?;
            if !modes.contains(&mode) {
                modes.push(mode);
            }
        }
    }
    Ok((!modes.is_empty()).then_some(modes))
}

fn selection_from(parsed: &ParsedArguments) -> Result<BlbSelection, CliError> {
    let mut active = 0;
    if !parsed.values("ref").is_empty() {
        active += 1;
    }
    if !parsed.values("checkpoint").is_empty() {
        active += 1;
    }
    if parsed.flag("checkpoints") {
        active += 1;
    }
    if parsed.flag("worktree") {
        active += 1;
    }
    if parsed.flag("head_only") {
        active += 1;
    }
    if active > 1 {
        return Err(CliError::usage(
            "choose only one of --ref, --checkpoint, --checkpoints, --worktree, or --head-only",
        ));
    }
    if !parsed.values("ref").is_empty() {
        Ok(BlbSelection::References(parsed.values("ref").to_vec()))
    } else if !parsed.values("checkpoint").is_empty() {
        Ok(BlbSelection::Names(parsed.values("checkpoint").to_vec()))
    } else if parsed.flag("checkpoints") {
        Ok(BlbSelection::Declared)
    } else if parsed.flag("head_only") {
        Ok(BlbSelection::HeadOnly)
    } else {
        Ok(BlbSelection::Worktree)
    }
}

fn combine_run_exit(current: i32, report: &BenchmarkReport, config: &BenchmarkConfig) -> i32 {
    let execution_failed = report.checkpoints.iter().any(|checkpoint| {
        checkpoint.status == ReportCheckpointStatus::Failed
            || checkpoint.benchmark_status == Some(ResultStatus::Failed)
    });
    let invalid = !report.validity.valid;
    let regressed = config.policy == PolicyMode::Strict
        && report.comparisons.iter().any(|comparison| {
            comparison.status == crate::report::OverallComparisonStatus::Regressed
        });
    let mut code = priority(current, 0);
    if regressed {
        code = priority(code, EXIT_REGRESSION);
    }
    if invalid {
        code = priority(code, EXIT_INVALID);
    }
    if execution_failed {
        code = priority(code, crate::cli::EXIT_EXECUTION);
    }
    code
}

fn combine_compare_exit(
    current: i32,
    report: &BenchmarkReport,
    config: &BenchmarkConfig,
    check: bool,
) -> i32 {
    let execution_failed = report.checkpoints.iter().any(|checkpoint| {
        checkpoint.status == ReportCheckpointStatus::Failed
            || checkpoint.benchmark_status == Some(ResultStatus::Failed)
    });
    let incompatible = report.comparisons.iter().any(|comparison| {
        !comparison.comparable
            || comparison.error.as_ref().is_some_and(|error| {
                error.contains("differs")
                    || error.contains("missing")
                    || error.contains("incompatible")
            })
            || comparison
                .metrics
                .iter()
                .any(|metric| metric.status == MetricStatus::NotComparable)
    });
    let regressed = (check || config.policy == PolicyMode::Strict)
        && report.comparisons.iter().any(|comparison| {
            comparison.status == crate::report::OverallComparisonStatus::Regressed
                || comparison.summary.regressed > 0
        });
    let mut code = priority(current, 0);
    if regressed {
        code = priority(code, EXIT_REGRESSION);
    }
    if !report.validity.valid {
        code = priority(code, EXIT_INVALID);
    }
    if incompatible {
        code = priority(code, EXIT_INCOMPATIBLE);
    }
    if execution_failed {
        code = priority(code, crate::cli::EXIT_EXECUTION);
    }
    code
}

fn priority(current: i32, candidate: i32) -> i32 {
    fn rank(code: i32) -> u8 {
        match code {
            0 => 0,
            crate::cli::EXIT_REGRESSION => 1,
            EXIT_INVALID => 2,
            EXIT_INCOMPATIBLE => 3,
            _ => 4,
        }
    }
    if rank(candidate) > rank(current) {
        candidate
    } else {
        current
    }
}

fn emit_outcomes(
    parsed: &ParsedArguments,
    current_dir: &Path,
    outcomes: &[external_runner::BlbRunOutcome],
    _command: &str,
) -> Result<(), CliError> {
    if parsed.flag("json") {
        if outcomes.len() == 1 {
            println!(
                "{}",
                outcomes[0]
                    .report
                    .to_json_pretty()
                    .map_err(|error| CliError::execution(error.to_string()))?
            );
        } else {
            let reports: Vec<_> = outcomes.iter().map(|outcome| &outcome.report).collect();
            println!(
                "{}",
                serde_json::to_string_pretty(&reports)
                    .map_err(|error| CliError::execution(error.to_string()))?
            );
        }
    } else {
        for outcome in outcomes {
            print!("{}", outcome.report.render_markdown());
            if let Some(written) = &outcome.written {
                println!("Saved report: {}", written.markdown.display());
                println!("Saved structured report: {}\n", written.json.display());
            }
        }
    }
    if outcomes.len() == 1 {
        write_extra_outputs(parsed, current_dir, &outcomes[0].report)?;
    } else {
        if let Some(path) = parsed.value("markdown") {
            let path = resolve_path(path, current_dir);
            let mut content = String::new();
            for outcome in outcomes {
                content.push_str(&outcome.report.render_markdown());
                content.push_str("\n---\n\n");
            }
            fs::write(&path, content).map_err(|error| CliError::execution(error.to_string()))?;
        }
        if let Some(path) = parsed.value("output") {
            let path = resolve_path(path, current_dir);
            let reports: Vec<_> = outcomes.iter().map(|outcome| &outcome.report).collect();
            fs::write(
                &path,
                serde_json::to_string_pretty(&reports)
                    .map_err(|error| CliError::execution(error.to_string()))?,
            )
            .map_err(|error| CliError::execution(error.to_string()))?;
        }
    }
    Ok(())
}

fn write_extra_outputs(
    parsed: &ParsedArguments,
    current_dir: &Path,
    report: &BenchmarkReport,
) -> Result<(), CliError> {
    if let Some(path) = parsed.value("output") {
        let path = resolve_path(path, current_dir);
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|error| CliError::execution(error.to_string()))?;
        }
        fs::write(
            &path,
            report
                .to_json_pretty()
                .map_err(|error| CliError::execution(error.to_string()))?,
        )
        .map_err(|error| CliError::execution(error.to_string()))?;
    }
    if let Some(path) = parsed.value("markdown") {
        let path = resolve_path(path, current_dir);
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|error| CliError::execution(error.to_string()))?;
        }
        fs::write(&path, report.render_markdown())
            .map_err(|error| CliError::execution(error.to_string()))?;
    }
    Ok(())
}

fn discovery_roots(parsed: &ParsedArguments, current_dir: &Path) -> Vec<PathBuf> {
    parsed
        .positionals
        .iter()
        .skip(1)
        .map(|path| resolve_path(path, current_dir))
        .collect()
}

fn resolve_path(value: &str, current_dir: &Path) -> PathBuf {
    let path = PathBuf::from(value);
    if path.is_absolute() {
        path
    } else {
        current_dir.join(path)
    }
}
