//! Command-line parsing and dispatch for `.blb` benchmarks.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

/// Exit status for successful execution.
pub const EXIT_OK: i32 = 0;
/// Exit status for invalid arguments or configuration.
pub const EXIT_USAGE: i32 = 2;
/// Exit status for benchmark execution or correctness failure.
pub const EXIT_EXECUTION: i32 = 3;
/// Exit status for a blocking regression under strict policy.
pub const EXIT_REGRESSION: i32 = 4;
/// Exit status for an invalid or incomplete result snapshot.
pub const EXIT_INVALID: i32 = 5;
/// Exit status for an incompatible comparison or non-reproducible replay.
pub const EXIT_INCOMPATIBLE: i32 = 6;

/// A command-line failure with an explicit process exit status.
#[derive(Debug)]
pub struct CliError {
    /// Human readable diagnostic to display for this failure.
    pub message: String,
    /// Process exit status associated with the failure.
    pub code: i32,
}

impl CliError {
    pub(crate) fn usage(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            code: EXIT_USAGE,
        }
    }

    pub(crate) fn execution(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            code: EXIT_EXECUTION,
        }
    }
}

/// Dispatch command arguments (excluding the executable name) relative to current_dir.
/// Returns the command's exit status or a diagnostic with a failure status.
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
        "list" => crate::blb_cli::run_list(&parsed, current_dir),
        "run" => crate::blb_cli::run_run(&parsed, current_dir),
        "compare" => crate::blb_cli::run_compare(&parsed, current_dir, false),
        "check" => crate::blb_cli::run_compare(&parsed, current_dir, true),
        "history" => crate::blb_cli::run_history(&parsed, current_dir),
        "baseline" => crate::blb_cli::run_baseline(&parsed, current_dir),
        "replay" => crate::blb_cli::run_replay(&parsed, current_dir),
        other => Err(CliError::usage(format!(
            "unknown command {other:?}\n\n{}",
            help()
        ))),
    }
}

fn help() -> String {
    "Boundless historical benchmark suite

Usage:
  boundless-benchmark list [--crate <crate>] [--benchmark <name>] [--json]
  boundless-benchmark run --crate <crate> --benchmark <name> [options]
  boundless-benchmark run --crate <crate> --all [options]
  boundless-benchmark compare --crate <crate> --benchmark <name> --from <ref|first|last> --to <ref|HEAD> [options]
  boundless-benchmark check --crate <crate> --benchmark <name> --from <ref|first|last> --to <ref|HEAD> [options]
  boundless-benchmark history --crate <crate> --benchmark <name> [--json]
  boundless-benchmark baseline show --crate <crate> --benchmark <name>
  boundless-benchmark replay <report.json|report.md> [--allow-current-toolchain] [--allow-changed-implementation]

Benchmark options:
  --profile smoke|standard|extended   Measurement profile (default: standard)
  --config <file.toml>                TOML configuration overrides
  --filter <text>                     Benchmark identifier/title filter
  --mode latency|throughput|allocations|memory|workload|custom
  --checkpoints                       Run declared checkpoints and automatic HEAD
  --head-only                         Run only committed HEAD
  --worktree                          Benchmark the current working tree (default)
  --checkpoint <name>                 Repeatable declared checkpoint selection
  --ref <git-ref>                     Repeatable arbitrary Git reference
  --timeout-ms <n>                    Per-worker timeout
  --tick-us <n>                       Logical interpolation tick
  --budget-us <n>                     Execution budget evaluated per tick
  --iterations <n> --repetitions <n> --warmup <n> --batch-size <n>
  --max-samples <n>                   Maximum adaptive timing samples
  --sampling-budget-ms <n>            Adaptive timing sampling time budget
  --relative-sample-error <fraction>  Adaptive sampling relative error target (0..1)
  --environment <id>                  Stable measurement environment identifier
  --policy warn|strict                Regression policy
  --output <file>                     Write structured JSON
  --markdown <file>                   Write a Markdown report
  --json                              Print machine-readable JSON
  --no-save                           Do not persist report logs

Exit codes: 0 valid/success; 2 usage/configuration; 3 execution/correctness failure;
4 strict regression; 5 invalid/incomplete result; 6 incompatible comparison or replay.
Historical execution uses detached temporary Git worktrees and never modifies the caller's checkout.
Replay restores the recorded subject, benchmark implementation and toolkit commits; it refuses
missing or changed sources instead of silently substituting the current implementation.
"
    .to_owned()
}

#[derive(Debug, Clone)]
pub(crate) struct ParsedArguments {
    pub(crate) positionals: Vec<String>,
    pub(crate) values: BTreeMap<String, Vec<String>>,
}

impl ParsedArguments {
    pub(crate) fn parse(arguments: &[String]) -> Result<Self, CliError> {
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
                        | "all"
                        | "allow_current_toolchain"
                        | "allow_changed_implementation"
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

    pub(crate) fn allowed(&self, allowed: &[&str]) -> Result<(), CliError> {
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

    pub(crate) fn value(&self, name: &str) -> Option<&str> {
        self.values
            .get(name)
            .and_then(|values| values.last())
            .map(String::as_str)
            .filter(|value| !value.is_empty())
    }

    pub(crate) fn values(&self, name: &str) -> &[String] {
        self.values.get(name).map(Vec::as_slice).unwrap_or(&[])
    }

    pub(crate) fn flag(&self, name: &str) -> bool {
        self.values.contains_key(name)
    }

    pub(crate) fn required(&self, name: &str) -> Result<&str, CliError> {
        self.value(name).ok_or_else(|| {
            CliError::usage(format!("missing required --{}", name.replace('_', "-")))
        })
    }

    pub(crate) fn number(&self, name: &str) -> Result<Option<u64>, CliError> {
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
