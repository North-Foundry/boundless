//! Standalone command-line interface for historical benchmark orchestration.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

use crate::comparison::{compare_checkpoint_history, compare_runs};
use crate::config::{BenchmarkConfig, MeasurementMode, PolicyMode, Profile};
use crate::definition::DiscoveredDefinition;
use crate::discovery;
use crate::environment::Environment;
use crate::git::GitRepository;
use crate::orchestrator::{CheckpointSelection, OrchestratorOptions, orchestrate};
use crate::registry::BenchmarkCategory;
use crate::reporting;
use crate::results::{BenchmarkRun, CheckpointStatus, ResultStatus};
use crate::storage::RunStore;
use crate::worker;

/// Exit status for successful execution.
pub const EXIT_OK: i32 = 0;
/// Exit status for invalid arguments or configuration.
pub const EXIT_USAGE: i32 = 2;
/// Exit status for benchmark execution or correctness failure.
pub const EXIT_EXECUTION: i32 = 3;
/// Exit status for a blocking regression under strict policy.
pub const EXIT_REGRESSION: i32 = 4;

/// A command-line failure with an explicit process exit status.
#[derive(Debug)]
pub struct CliError {
    pub message: String,
    pub code: i32,
}

impl CliError {
    fn usage(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            code: EXIT_USAGE,
        }
    }

    fn execution(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            code: EXIT_EXECUTION,
        }
    }
}

/// Parse and execute the command line.
pub fn run(arguments: Vec<String>, current_dir: &Path) -> Result<i32, CliError> {
    let parsed = ParsedArguments::parse(&arguments)?;
    let Some(command) = parsed.positionals.first().map(String::as_str) else {
        println!("{}", help());
        return Ok(EXIT_OK);
    };
    match command {
        "help" | "--help" | "-h" => {
            println!("{}", help());
            Ok(EXIT_OK)
        }
        "version" | "--version" => {
            println!("boundless-benchmark {}", env!("CARGO_PKG_VERSION"));
            Ok(EXIT_OK)
        }
        "worker" => run_worker(&parsed, current_dir),
        "list" => run_list(&parsed, current_dir),
        "run" => run_benchmarks(&parsed, current_dir),
        "compare" => run_compare(&parsed, current_dir, false),
        "check" => run_compare(&parsed, current_dir, true),
        "compare-results" => run_compare_results(&parsed, current_dir, false),
        "show" => run_show(&parsed, current_dir),
        "history" => run_history(&parsed, current_dir),
        "baseline" => run_baseline(&parsed, current_dir),
        "environment" => run_environment(&parsed, current_dir),
        other => Err(CliError::usage(format!(
            "unknown command {other:?}\n\n{}",
            help()
        ))),
    }
}

fn run_worker(parsed: &ParsedArguments, _current_dir: &Path) -> Result<i32, CliError> {
    parsed.allowed(&["request", "response"])?;
    let request = parsed.required("request")?;
    let response = parsed.required("response")?;
    worker::run_worker_file(Path::new(request), Path::new(response))
        .map(|()| EXIT_OK)
        .map_err(|error| CliError::execution(error.to_string()))
}

fn run_list(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    parsed.allowed(&["category", "json", "config", "profile"])?;
    let repository =
        GitRepository::discover(current_dir).map_err(|error| CliError::usage(error.to_string()))?;
    let roots = discovery_roots(parsed, current_dir);
    let mut definitions = discovery::discover(&roots, repository.root())
        .map_err(|error| CliError::usage(error.to_string()))?;
    let category = parsed
        .value("category")
        .map(|value| {
            BenchmarkCategory::parse(value)
                .ok_or_else(|| CliError::usage(format!("unknown category {value:?}")))
        })
        .transpose()?;
    definitions = filter_definitions(definitions, &[], category)?;
    if parsed.flag("json") {
        let entries: Vec<_> = definitions
            .iter()
            .map(|discovered| {
                serde_json::json!({
                    "file": discovered.display_path,
                    "title": discovered.definition.title,
                    "description": discovered.definition.description,
                    "workload_id": discovered.definition.workload_id,
                    "workload_version": discovered.definition.workload_version,
                    "parameters": discovered.definition.parameters,
                    "checkpoints": discovered.definition.checkpoints_with_head()
                        .into_iter()
                        .map(|checkpoint| serde_json::json!({
                            "name": checkpoint.name,
                            "git": checkpoint.git,
                            "annotation": checkpoint.annotation,
                        }))
                        .collect::<Vec<_>>(),
                })
            })
            .collect();
        println!(
            "{}",
            serde_json::to_string_pretty(&entries)
                .map_err(|error| CliError::execution(error.to_string()))?
        );
    } else {
        for discovered in &definitions {
            println!(
                "{}\n  {} @ {}  [{}]",
                discovered.display_path,
                discovered.definition.workload_id,
                discovered.definition.workload_version,
                discovered.definition.title
            );
            let checkpoints = discovered.definition.checkpoints_with_head();
            println!(
                "  checkpoints: {}",
                checkpoints
                    .iter()
                    .map(|checkpoint| checkpoint.name.clone())
                    .collect::<Vec<_>>()
                    .join(", ")
            );
        }
        println!("\n{} definition(s)", definitions.len());
    }
    Ok(EXIT_OK)
}

fn run_benchmarks(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    parsed.allowed(&[
        "profile",
        "config",
        "filter",
        "mode",
        "tick_us",
        "budget_us",
        "iterations",
        "repetitions",
        "warmup",
        "batch_size",
        "seed",
        "max_duration_ms",
        "storage",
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
        "category",
        "allow_cross_environment",
        "against_baseline",
    ])?;
    let mut config = load_config(parsed, current_dir)?;
    apply_measurement_overrides(parsed, &mut config)?;
    let repository =
        GitRepository::discover(current_dir).map_err(|error| CliError::usage(error.to_string()))?;
    let roots = discovery_roots(parsed, current_dir);
    let definitions = discovery::discover(&roots, repository.root())
        .map_err(|error| CliError::usage(error.to_string()))?;
    let category = parsed
        .value("category")
        .map(|value| {
            BenchmarkCategory::parse(value)
                .ok_or_else(|| CliError::usage(format!("unknown category {value:?}")))
        })
        .transpose()?;
    let definitions = filter_definitions(definitions, &config.filters, category)?;
    if definitions.is_empty() {
        return Err(CliError::usage("no benchmark definitions matched"));
    }
    let selection = selection_from(parsed)?;
    let outcome = orchestrate(&OrchestratorOptions {
        repository_root: repository.root().to_path_buf(),
        definitions,
        config: config.clone(),
        selection,
    })
    .map_err(|error| CliError::execution(error.to_string()))?;

    let has_failed = outcome.run.definitions.iter().any(|definition| {
        definition.checkpoints.iter().any(|checkpoint| {
            checkpoint.status == CheckpointStatus::Failed
                || checkpoint
                    .measurement
                    .as_ref()
                    .is_some_and(|measurement| measurement.status == ResultStatus::Failed)
        })
    });
    let measured = outcome.run.definitions.iter().any(|definition| {
        definition
            .checkpoints
            .iter()
            .any(|checkpoint| checkpoint.status == CheckpointStatus::Measured)
    });

    if parsed.flag("json") {
        println!(
            "{}",
            outcome
                .run
                .to_json_pretty()
                .map_err(|error| CliError::execution(error.to_string()))?
        );
    } else {
        print!("{}", reporting::render_outcome(&outcome));
    }

    if let Some(path) = parsed.value("output") {
        let path = resolve_path(path, current_dir);
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|error| CliError::execution(error.to_string()))?;
        }
        fs::write(
            &path,
            outcome
                .run
                .to_json_pretty()
                .map_err(|error| CliError::execution(error.to_string()))?,
        )
        .map_err(|error| CliError::execution(error.to_string()))?;
        if !parsed.flag("json") {
            println!("Wrote {}", path.display());
        }
    }
    if let Some(path) = parsed.value("markdown") {
        let path = resolve_path(path, current_dir);
        fs::write(&path, reporting::render_markdown(&outcome.run))
            .map_err(|error| CliError::execution(error.to_string()))?;
        if !parsed.flag("json") {
            println!("Wrote {}", path.display());
        }
    }

    if !parsed.flag("no_save") {
        let store = RunStore::new(config.storage_dir.clone());
        match store.save_run(&outcome.run) {
            Ok(stored) => {
                if !parsed.flag("json") {
                    println!(
                        "Saved run {} to {}",
                        outcome.run.run_id,
                        stored.path.display()
                    );
                }
            }
            Err(error) => {
                return Err(CliError::execution(format!(
                    "cannot persist benchmark run: {error}"
                )));
            }
        }
    }

    if parsed.flag("against_baseline") {
        if has_failed {
            return Ok(EXIT_EXECUTION);
        }
        let store = RunStore::new(config.storage_dir.clone());
        match store.load_baseline(&config.environment_id, config.profile.as_str()) {
            Ok(baseline) => {
                let stored = store
                    .baseline_run(&baseline)
                    .map_err(|error| CliError::execution(error.to_string()))?;
                let comparison = compare_runs(
                    &stored.run,
                    &outcome.run,
                    &config.policy,
                    parsed.flag("allow_cross_environment"),
                );
                if !parsed.flag("json") {
                    print!("\n{}", reporting::render_run_comparison(&comparison));
                }
                if !baseline.trusted && !parsed.flag("json") {
                    println!("warning: baseline is not trusted (dirty or unknown revision)");
                }
                if comparison.failed > 0 {
                    return Ok(EXIT_EXECUTION);
                }
                if config.policy.mode == PolicyMode::Strict && comparison.blocking {
                    return Ok(EXIT_REGRESSION);
                }
            }
            Err(error) => {
                if !parsed.flag("json") {
                    println!("warning: no baseline comparison was performed: {error}");
                }
            }
        }
    }

    if has_failed {
        return Ok(EXIT_EXECUTION);
    }
    if !measured {
        return Err(CliError::execution(
            "no checkpoint could be measured; see UNSUPPORTED rows",
        ));
    }
    if config.policy.mode == PolicyMode::Strict {
        let regressed = outcome.run.definitions.iter().any(|definition| {
            compare_checkpoint_history(definition, &config.policy)
                .checkpoints
                .iter()
                .flat_map(|checkpoint| &checkpoint.metrics)
                .any(|metric| metric.status == crate::comparison::MetricStatus::Regressed)
        });
        if regressed {
            return Ok(EXIT_REGRESSION);
        }
    }
    Ok(EXIT_OK)
}

fn run_compare(parsed: &ParsedArguments, current_dir: &Path, check: bool) -> Result<i32, CliError> {
    parsed.allowed(&[
        "base",
        "head",
        "profile",
        "config",
        "filter",
        "mode",
        "tick_us",
        "budget_us",
        "iterations",
        "repetitions",
        "warmup",
        "batch_size",
        "seed",
        "max_duration_ms",
        "storage",
        "environment",
        "policy",
        "output",
        "markdown",
        "no_save",
        "json",
        "category",
        "allow_cross_environment",
        "checkpoint",
        "ref",
        "checkpoints",
        "head_only",
        "worktree",
        "against_baseline",
        "run",
    ])?;
    let mut config = load_config(parsed, current_dir)?;
    apply_measurement_overrides(parsed, &mut config)?;
    if parsed.flag("against_baseline") {
        let run_id = parsed.required("run")?;
        let store = store_from(parsed, current_dir)?;
        let baseline = store
            .load_baseline(&config.environment_id, config.profile.as_str())
            .map_err(|error| CliError::execution(error.to_string()))?;
        let baseline_run = store
            .baseline_run(&baseline)
            .map_err(|error| CliError::execution(error.to_string()))?;
        let candidate = store
            .find_run(run_id)
            .map_err(|error| CliError::execution(error.to_string()))?;
        let comparison = compare_runs(
            &baseline_run.run,
            &candidate.run,
            &config.policy,
            parsed.flag("allow_cross_environment"),
        );
        if parsed.flag("json") {
            println!(
                "{}",
                serde_json::to_string_pretty(&comparison)
                    .map_err(|error| CliError::execution(error.to_string()))?
            );
        } else {
            print!("{}", reporting::render_run_comparison(&comparison));
            if !baseline.trusted {
                println!("warning: baseline is not trusted (dirty or unknown revision)");
            }
        }
        if comparison.failed > 0 {
            return Ok(EXIT_EXECUTION);
        }
        if check && comparison.blocking {
            return Ok(EXIT_REGRESSION);
        }
        return Ok(EXIT_OK);
    }
    let base = parsed
        .value("base")
        .ok_or_else(|| CliError::usage("compare requires --base <git-ref>"))?
        .to_owned();
    let head = parsed
        .value("head")
        .ok_or_else(|| CliError::usage("compare requires --head <git-ref>"))?
        .to_owned();
    let repository =
        GitRepository::discover(current_dir).map_err(|error| CliError::usage(error.to_string()))?;
    let roots = discovery_roots(parsed, current_dir);
    let definitions = discovery::discover(&roots, repository.root())
        .map_err(|error| CliError::usage(error.to_string()))?;
    let category = parsed
        .value("category")
        .map(|value| {
            BenchmarkCategory::parse(value)
                .ok_or_else(|| CliError::usage(format!("unknown category {value:?}")))
        })
        .transpose()?;
    let definitions = filter_definitions(definitions, &config.filters, category)?;
    if definitions.is_empty() {
        return Err(CliError::usage("no benchmark definitions matched"));
    }
    let outcome = orchestrate(&OrchestratorOptions {
        repository_root: repository.root().to_path_buf(),
        definitions,
        config: config.clone(),
        selection: CheckpointSelection::BaseHead { base, head },
    })
    .map_err(|error| CliError::execution(error.to_string()))?;
    let (baseline, candidate) = split_base_head(&outcome.run)?;
    let comparison = compare_runs(
        &baseline,
        &candidate,
        &config.policy,
        parsed.flag("allow_cross_environment"),
    );
    if parsed.flag("json") {
        println!(
            "{}",
            serde_json::to_string_pretty(&comparison)
                .map_err(|error| CliError::execution(error.to_string()))?
        );
    } else {
        print!("{}", reporting::render_run_comparison(&comparison));
    }
    if let Some(path) = parsed.value("output") {
        let path = resolve_path(path, current_dir);
        fs::write(
            &path,
            serde_json::to_string_pretty(&comparison)
                .map_err(|error| CliError::execution(error.to_string()))?,
        )
        .map_err(|error| CliError::execution(error.to_string()))?;
    }
    if let Some(path) = parsed.value("markdown") {
        let path = resolve_path(path, current_dir);
        fs::write(&path, reporting::render_markdown(&candidate))
            .map_err(|error| CliError::execution(error.to_string()))?;
    }
    if comparison.failed > 0 {
        return Ok(EXIT_EXECUTION);
    }
    if check && comparison.blocking {
        return Ok(EXIT_REGRESSION);
    }
    Ok(EXIT_OK)
}

fn run_compare_results(
    parsed: &ParsedArguments,
    current_dir: &Path,
    check: bool,
) -> Result<i32, CliError> {
    parsed.allowed(&[
        "baseline",
        "candidate",
        "policy",
        "json",
        "allow_cross_environment",
        "output",
    ])?;
    let baseline_arg = parsed
        .value("baseline")
        .ok_or_else(|| CliError::usage("compare-results requires --baseline <file>"))?;
    let candidate_arg = parsed
        .value("candidate")
        .ok_or_else(|| CliError::usage("compare-results requires --candidate <file>"))?;
    let baseline = load_run_reference(baseline_arg, current_dir)?;
    let candidate = load_run_reference(candidate_arg, current_dir)?;
    let mut config = BenchmarkConfig::for_profile(Profile::Standard);
    if let Some(policy) = parsed.value("policy") {
        config.policy.mode = PolicyMode::parse(policy)
            .ok_or_else(|| CliError::usage(format!("unknown policy {policy:?}")))?;
    }
    let comparison = compare_runs(
        &baseline,
        &candidate,
        &config.policy,
        parsed.flag("allow_cross_environment"),
    );
    if parsed.flag("json") {
        println!(
            "{}",
            serde_json::to_string_pretty(&comparison)
                .map_err(|error| CliError::execution(error.to_string()))?
        );
    } else {
        print!("{}", reporting::render_run_comparison(&comparison));
    }
    if comparison.failed > 0 {
        return Ok(EXIT_EXECUTION);
    }
    if check && comparison.blocking {
        return Ok(EXIT_REGRESSION);
    }
    Ok(EXIT_OK)
}

fn run_show(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    parsed.allowed(&["json", "storage"])?;
    let reference = parsed
        .positionals
        .get(1)
        .ok_or_else(|| CliError::usage("show requires a result file or run identifier"))?;
    let run = load_run_reference_with_storage(reference, parsed.value("storage"), current_dir)?;
    if parsed.flag("json") {
        println!(
            "{}",
            run.to_json_pretty()
                .map_err(|error| CliError::execution(error.to_string()))?
        );
    } else {
        print!("{}", reporting::render_run(&run));
        for definition in &run.definitions {
            print!(
                "{}",
                reporting::render_definition_comparison(&compare_checkpoint_history(
                    definition,
                    &BenchmarkConfig::for_profile(Profile::Standard).policy
                ))
            );
        }
    }
    Ok(EXIT_OK)
}

fn run_history(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    parsed.allowed(&["benchmark", "json", "storage", "profile"])?;
    let store = store_from(parsed, current_dir)?;
    let runs = store
        .list_runs()
        .map_err(|error| CliError::execution(error.to_string()))?;
    if parsed.flag("json") {
        let summaries: Vec<_> = runs
            .iter()
            .map(|stored| {
                serde_json::json!({
                    "run_id": stored.run.run_id,
                    "created_at": stored.run.created_at,
                    "profile": stored.run.configuration.profile,
                    "environment": stored.run.environment.id,
                    "definitions": stored.run.definitions.len(),
                    "path": stored.path,
                })
            })
            .collect();
        println!(
            "{}",
            serde_json::to_string_pretty(&summaries)
                .map_err(|error| CliError::execution(error.to_string()))?
        );
    } else {
        print!(
            "{}",
            reporting::render_history(&runs, parsed.value("benchmark"))
        );
    }
    Ok(EXIT_OK)
}

fn run_baseline(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    let Some(subcommand) = parsed.positionals.get(1).map(String::as_str) else {
        return Err(CliError::usage(
            "baseline requires 'set' or 'show'\n\n".to_owned() + &help(),
        ));
    };
    match subcommand {
        "set" => {
            parsed.allowed(&["run", "storage", "profile"])?;
            let run_id = parsed
                .required("run")
                .map_err(|_| CliError::usage("baseline set requires --run <run-id>"))?;
            let store = store_from(parsed, current_dir)?;
            let stored = store
                .find_run(run_id)
                .map_err(|error| CliError::execution(error.to_string()))?;
            let baseline = store
                .set_baseline(&stored)
                .map_err(|error| CliError::execution(error.to_string()))?;
            println!(
                "{}",
                serde_json::to_string_pretty(&baseline)
                    .map_err(|error| CliError::execution(error.to_string()))?
            );
            if !baseline.trusted {
                println!("warning: baseline is not trusted (dirty or unknown revision)");
            }
            Ok(EXIT_OK)
        }
        "show" => {
            parsed.allowed(&["storage", "profile", "environment", "json"])?;
            let store = store_from(parsed, current_dir)?;
            let environment = parsed.value("environment").unwrap_or("local-development");
            let profile = parsed.value("profile").unwrap_or("standard");
            let baseline = store
                .load_baseline(environment, profile)
                .map_err(|error| CliError::execution(error.to_string()))?;
            if parsed.flag("json") {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&baseline)
                        .map_err(|error| CliError::execution(error.to_string()))?
                );
            } else {
                println!(
                    "Baseline {}: run {} commit {} trusted={}",
                    baseline.created_at,
                    baseline.run_id,
                    &baseline.commit[..baseline.commit.len().min(12)],
                    baseline.trusted
                );
            }
            Ok(EXIT_OK)
        }
        other => Err(CliError::usage(format!(
            "unknown baseline command {other:?}"
        ))),
    }
}

fn run_environment(parsed: &ParsedArguments, current_dir: &Path) -> Result<i32, CliError> {
    parsed.allowed(&["json", "environment", "profile"])?;
    let environment_id = parsed.value("environment").unwrap_or("local-development");
    let environment =
        Environment::collect(environment_id).map_err(|error| CliError::usage(error.to_string()))?;
    if parsed.flag("json") {
        println!(
            "{}",
            serde_json::to_string_pretty(&environment)
                .map_err(|error| CliError::execution(error.to_string()))?
        );
    } else {
        println!("Environment: {}", environment.id);
        println!("OS: {:?} {:?}", environment.os, environment.os_version);
        println!("Architecture: {:?}", environment.architecture);
        println!("CPU: {:?}", environment.cpu_model);
        println!(
            "Logical processors: {:?}, physical cores: {:?}",
            environment.logical_processors, environment.physical_cores
        );
        println!("Memory: {:?} bytes", environment.available_memory_bytes);
        println!(
            "Rust: {:?} ({:?})",
            environment.rustc_version, environment.rustc_host
        );
        println!(
            "Build: {} / {}",
            environment.build_profile, environment.optimization
        );
        println!("CPU governor: {:?}", environment.cpu_governor);
    }
    let _ = current_dir;
    Ok(EXIT_OK)
}

fn split_base_head(run: &BenchmarkRun) -> Result<(BenchmarkRun, BenchmarkRun), CliError> {
    let mut baseline = run.clone();
    let mut candidate = run.clone();
    let mut base_definitions = Vec::new();
    let mut candidate_definitions = Vec::new();
    for definition in &run.definitions {
        let base = definition
            .checkpoints
            .iter()
            .find(|checkpoint| checkpoint.name == "BASE");
        let head = definition
            .checkpoints
            .iter()
            .find(|checkpoint| checkpoint.name == "HEAD");
        let (Some(base), Some(head)) = (base, head) else {
            return Err(CliError::execution(
                "base/head comparison did not produce both checkpoint rows",
            ));
        };
        let mut base_definition = definition.clone();
        base_definition.checkpoints = vec![base.clone()];
        let mut head_definition = definition.clone();
        head_definition.checkpoints = vec![head.clone()];
        base_definitions.push(base_definition);
        candidate_definitions.push(head_definition);
    }
    baseline.definitions = base_definitions;
    candidate.definitions = candidate_definitions;
    Ok((baseline, candidate))
}

fn load_run_reference(reference: &str, current_dir: &Path) -> Result<BenchmarkRun, CliError> {
    load_run_reference_with_storage(reference, None, current_dir)
}

fn load_run_reference_with_storage(
    reference: &str,
    storage: Option<&str>,
    current_dir: &Path,
) -> Result<BenchmarkRun, CliError> {
    let path = resolve_path(reference, current_dir);
    if path.is_file() {
        let store = RunStore::new(storage.unwrap_or(crate::config::DEFAULT_STORAGE_DIR));
        return store
            .load_run(&path)
            .map_err(|error| CliError::execution(error.to_string()));
    }
    let store = RunStore::new(
        storage
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(crate::config::DEFAULT_STORAGE_DIR)),
    );
    store
        .find_run(reference)
        .map(|stored| stored.run)
        .map_err(|error| CliError::execution(error.to_string()))
}

fn load_config(parsed: &ParsedArguments, current_dir: &Path) -> Result<BenchmarkConfig, CliError> {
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
    if let Some(mode) = parsed.value("mode") {
        let mode = MeasurementMode::parse(mode)
            .ok_or_else(|| CliError::usage(format!("unknown measurement mode {mode:?}")))?;
        config.modes = vec![mode];
        config.explicit.insert("modes".to_owned());
    }
    if let Some(policy) = parsed.value("policy") {
        config.policy.mode = PolicyMode::parse(policy)
            .ok_or_else(|| CliError::usage(format!("unknown policy {policy:?}")))?;
    }
    Ok(config)
}

fn apply_measurement_overrides(
    parsed: &ParsedArguments,
    config: &mut BenchmarkConfig,
) -> Result<(), CliError> {
    if let Some(value) = parsed.number("tick_us")? {
        config.logical_tick_ns = value
            .checked_mul(1_000)
            .ok_or_else(|| CliError::usage("tick_us overflows the nanosecond range"))?;
        if config.execution_budget_ns == 1_000_000 {
            config.execution_budget_ns = config.logical_tick_ns;
        }
        config.explicit.insert("logical_tick_ns".to_owned());
    }
    if let Some(value) = parsed.number("budget_us")? {
        config.execution_budget_ns = value
            .checked_mul(1_000)
            .ok_or_else(|| CliError::usage("budget_us overflows the nanosecond range"))?;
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
    if let Some(value) = parsed.value("storage") {
        config.storage_dir = resolve_path(value, Path::new("."));
    }
    if let Some(value) = parsed.value("environment") {
        config.environment_id = value.to_owned();
    }
    config.filters = parsed.values("filter").to_vec();
    config
        .validate()
        .map_err(|error| CliError::usage(error.to_string()))?;
    Ok(())
}

fn selection_from(parsed: &ParsedArguments) -> Result<CheckpointSelection, CliError> {
    if !parsed.values("ref").is_empty() {
        return Ok(CheckpointSelection::References(
            parsed.values("ref").to_vec(),
        ));
    }
    if !parsed.values("checkpoint").is_empty() {
        return Ok(CheckpointSelection::Names(
            parsed.values("checkpoint").to_vec(),
        ));
    }
    if parsed.flag("worktree") {
        return Ok(CheckpointSelection::Worktree);
    }
    if parsed.flag("head_only") {
        return Ok(CheckpointSelection::HeadOnly);
    }
    Ok(CheckpointSelection::Declared)
}

fn filter_definitions(
    definitions: Vec<DiscoveredDefinition>,
    filters: &[String],
    category: Option<BenchmarkCategory>,
) -> Result<Vec<DiscoveredDefinition>, CliError> {
    let registry =
        worker::standard_registry().map_err(|error| CliError::execution(error.to_string()))?;
    Ok(definitions
        .into_iter()
        .filter(|discovered| {
            let descriptor = registry.get(
                &discovered.definition.workload_id,
                discovered.definition.workload_version,
            );
            let category_matches = category.is_none_or(|category| {
                descriptor
                    .map(|descriptor| descriptor.descriptor().category == category)
                    .unwrap_or_else(|| {
                        discovered
                            .definition
                            .workload_id
                            .starts_with(category.as_str())
                    })
            });
            let filter_matches = filters.is_empty()
                || filters.iter().any(|filter| {
                    discovered
                        .definition
                        .workload_id
                        .to_ascii_lowercase()
                        .contains(&filter.to_ascii_lowercase())
                        || discovered
                            .display_path
                            .to_ascii_lowercase()
                            .contains(&filter.to_ascii_lowercase())
                });
            category_matches && filter_matches
        })
        .collect())
}

fn discovery_roots(parsed: &ParsedArguments, current_dir: &Path) -> Vec<PathBuf> {
    parsed
        .positionals
        .iter()
        .skip(1)
        .map(|path| resolve_path(path, current_dir))
        .collect()
}

fn store_from(parsed: &ParsedArguments, current_dir: &Path) -> Result<RunStore, CliError> {
    let path = parsed
        .value("storage")
        .map(|value| resolve_path(value, current_dir))
        .unwrap_or_else(|| PathBuf::from(crate::config::DEFAULT_STORAGE_DIR));
    Ok(RunStore::new(path))
}

fn resolve_path(value: &str, current_dir: &Path) -> PathBuf {
    let path = PathBuf::from(value);
    if path.is_absolute() {
        path
    } else {
        current_dir.join(path)
    }
}

fn help() -> String {
    "Boundless historical benchmark suite

Usage:
  boundless-benchmark list [paths...] [--category <category>] [--json]
  boundless-benchmark run [paths...] [options]
  boundless-benchmark compare --base <git-ref> --head <git-ref> [paths...] [options]
  boundless-benchmark check --base <git-ref> --head <git-ref> [paths...] [--policy strict]
  boundless-benchmark compare-results --baseline <file|run-id> --candidate <file|run-id>
  boundless-benchmark show <file|run-id> [--json]
  boundless-benchmark history [--benchmark <id>] [--json]
  boundless-benchmark baseline set --run <run-id>
  boundless-benchmark baseline show [--profile <profile>] [--environment <id>]
  boundless-benchmark environment [--json]

Run options:
  --profile smoke|standard|extended   Measurement profile (default: standard)
  --config <file.toml>                TOML configuration overrides
  --filter <text>                     Repeatable workload/file filter
  --category <category>               Restrict to one workload category
  --mode latency|throughput|allocations
  --checkpoints                       Run declared checkpoints and automatic HEAD
  --head-only                         Run only committed HEAD
  --worktree                          Benchmark the current working tree
  --checkpoint <name>                 Repeatable declared checkpoint selection
  --ref <git-ref>                     Repeatable arbitrary Git reference
  --tick-us <n>                       Logical interpolation tick
  --budget-us <n>                     Execution budget evaluated per tick
  --iterations <n> --repetitions <n> --warmup <n> --batch-size <n>
  --storage <dir>                     Benchmark history directory (default: .benchmarks)
  --environment <id>                  Stable measurement environment identifier
  --policy warn|strict                Regression policy
  --output <file>                     Write structured JSON
  --markdown <file>                   Write a Markdown summary
  --json                              Print machine-readable JSON
  --no-save                           Do not persist the run

Historical execution builds each required commit in a detached temporary Git
worktree. The caller's checkout is never modified.
"
    .to_owned()
}

#[derive(Debug)]
struct ParsedArguments {
    positionals: Vec<String>,
    values: BTreeMap<String, Vec<String>>,
}

impl ParsedArguments {
    fn parse(arguments: &[String]) -> Result<Self, CliError> {
        let mut positionals = Vec::new();
        let mut values: BTreeMap<String, Vec<String>> = BTreeMap::new();
        let mut index = 0;
        let mut positional_only = false;
        while index < arguments.len() {
            let argument = &arguments[index];
            if positional_only {
                positionals.push(argument.clone());
                index += 1;
                continue;
            }
            if argument == "--" {
                positional_only = true;
                index += 1;
                continue;
            }
            if let Some(name) = argument.strip_prefix("--") {
                let (name, inline) = match name.split_once('=') {
                    Some((name, value)) => (name, Some(value.to_owned())),
                    None => (name, None),
                };
                let key = name.replace('-', "_");
                let value = if let Some(value) = inline {
                    value
                } else if matches!(
                    key.as_str(),
                    "json"
                        | "no_save"
                        | "head_only"
                        | "checkpoints"
                        | "worktree"
                        | "against_baseline"
                        | "allow_cross_environment"
                        | "help"
                        | "version"
                ) {
                    String::new()
                } else if index + 1 < arguments.len() && !arguments[index + 1].starts_with("--") {
                    index += 1;
                    arguments[index].clone()
                } else {
                    String::new()
                };
                values.entry(key).or_default().push(value);
                index += 1;
                continue;
            }
            positionals.push(argument.clone());
            index += 1;
        }
        Ok(Self {
            positionals,
            values,
        })
    }

    fn allowed(&self, allowed: &[&str]) -> Result<(), CliError> {
        let allowed: BTreeSet<&str> = allowed.iter().copied().collect();
        for key in self.values.keys() {
            if !allowed.contains(key.as_str()) {
                return Err(CliError::usage(format!(
                    "unknown option --{}",
                    key.replace('_', "-")
                )));
            }
        }
        Ok(())
    }

    fn value(&self, name: &str) -> Option<&str> {
        self.values
            .get(name)
            .and_then(|values| values.last())
            .map(String::as_str)
            .filter(|value| !value.is_empty())
    }

    fn values(&self, name: &str) -> &[String] {
        self.values.get(name).map(Vec::as_slice).unwrap_or(&[])
    }

    fn flag(&self, name: &str) -> bool {
        self.values.contains_key(name)
    }

    fn required(&self, name: &str) -> Result<&str, CliError> {
        self.value(name).ok_or_else(|| {
            CliError::usage(format!("missing required --{}", name.replace('_', "-")))
        })
    }

    fn number(&self, name: &str) -> Result<Option<u64>, CliError> {
        self.value(name)
            .map(|value| {
                value.parse::<u64>().map_err(|_| {
                    CliError::usage(format!(
                        "--{} must be a positive integer",
                        name.replace('_', "-")
                    ))
                })
            })
            .transpose()
    }
}
