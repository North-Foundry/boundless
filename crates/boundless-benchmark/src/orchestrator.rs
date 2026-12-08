//! Historical benchmark orchestration: definitions, Git checkpoints, worktrees,
//! worker builds, execution, and ordered checkpoint results.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::SystemTime;

use thiserror::Error;

use crate::build::{BuildManager, BuildOutcome, BuildProvenance, worker_fingerprint};
use crate::config::BenchmarkConfig;
use crate::definition::{
    BenchmarkCheckpoint, DiscoveredDefinition, HEAD_CHECKPOINT, WORKTREE_CHECKPOINT,
};
use crate::environment::Environment;
use crate::git::GitRepository;
use crate::protocol::{WORKER_PROTOCOL_VERSION, WorkerFailureKind, WorkerRequest, WorkerResponse};
use crate::registry::{MEASUREMENT_IMPLEMENTATION_VERSION, WORKLOAD_REGISTRY_VERSION};
use crate::results::{
    BenchmarkRun, CheckpointResult, CheckpointStatus, DefinitionResult, RunConfiguration,
    SCHEMA_VERSION,
};
use crate::revision::{Revision, format_utc, generate_run_id};

static TEMP_COUNTER: AtomicUsize = AtomicUsize::new(0);

/// Which checkpoints an orchestration run should execute.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CheckpointSelection {
    /// Declared checkpoints followed by automatic HEAD.
    Declared,
    /// Only the committed HEAD revision.
    HeadOnly,
    /// The current working tree, including uncommitted changes.
    Worktree,
    /// Named declared checkpoints, optionally including HEAD or WORKTREE.
    Names(Vec<String>),
    /// Arbitrary Git references, each used as one checkpoint.
    References(Vec<String>),
    /// An explicit base/head comparison on the same runner.
    BaseHead { base: String, head: String },
}

/// One resolved checkpoint ready for execution.
#[derive(Clone, Debug)]
pub struct ResolvedCheckpoint {
    pub name: String,
    pub git_reference: String,
    pub commit: String,
    pub annotation: Option<String>,
    pub comment: Option<String>,
    pub dirty_fingerprint: Option<String>,
}

/// Inputs for one orchestration run.
#[derive(Clone, Debug)]
pub struct OrchestratorOptions {
    pub repository_root: PathBuf,
    pub definitions: Vec<DiscoveredDefinition>,
    pub config: BenchmarkConfig,
    pub selection: CheckpointSelection,
}

/// Output of one orchestration run.
#[derive(Clone, Debug)]
pub struct OrchestrationOutcome {
    pub run: BenchmarkRun,
    pub working_tree_used: bool,
}

/// Execute all selected definitions and checkpoints sequentially.
pub fn orchestrate(
    options: &OrchestratorOptions,
) -> Result<OrchestrationOutcome, OrchestratorError> {
    let repository = GitRepository::discover(&options.repository_root)?;
    let head = repository.head()?;
    let source_fingerprint = repository.source_fingerprint()?;
    let environment = Environment::collect(&options.config.environment_id)?;
    let orchestrator_revision = Revision::from_build();
    let mut build_manager = BuildManager::new();
    let mut definitions = Vec::with_capacity(options.definitions.len());
    let mut calibration = None;
    let mut working_tree_used = false;

    for discovered in &options.definitions {
        let checkpoints = resolve_checkpoints(
            &repository,
            &head,
            &source_fingerprint,
            &options.selection,
            discovered,
        )?;
        let measurement = discovered.definition.measurement.resolve(&options.config)?;
        let request = WorkerRequest {
            protocol_version: WORKER_PROTOCOL_VERSION,
            workload_id: discovered.definition.workload_id.clone(),
            workload_version: discovered.definition.workload_version,
            parameters: discovered.definition.parameters.clone(),
            settings: measurement.settings.clone(),
            modes: measurement.modes.clone(),
        };
        let mut rows = Vec::with_capacity(checkpoints.len());
        for checkpoint in &checkpoints {
            if checkpoint.name == WORKTREE_CHECKPOINT {
                working_tree_used = true;
            }
            let row = execute_checkpoint(
                &repository,
                &mut build_manager,
                checkpoint,
                &request,
                &mut calibration,
            )?;
            rows.push(row);
        }
        definitions.push(DefinitionResult {
            file: discovered.display_path.clone(),
            digest: discovered.digest.clone(),
            title: discovered.definition.title.clone(),
            description: discovered.definition.description.clone(),
            workload_id: discovered.definition.workload_id.clone(),
            workload_version: discovered.definition.workload_version,
            parameters: discovered.definition.parameters.clone(),
            measurement,
            checkpoints: rows,
        });
    }

    let calibration = calibration.unwrap_or_else(|| crate::measurement::calibrate(2_000));
    let created_at = format_utc(SystemTime::now());
    let run_id = generate_run_id(&orchestrator_revision, SystemTime::now());
    let run = BenchmarkRun {
        schema_version: SCHEMA_VERSION,
        run_id,
        created_at,
        benchmark_tool_version: env!("CARGO_PKG_VERSION").to_owned(),
        orchestrator_revision,
        environment,
        configuration: RunConfiguration::from(&options.config),
        calibration: Some(calibration),
        definitions,
    };
    run.validate()
        .map_err(|error| OrchestratorError::Result(error.to_string()))?;
    Ok(OrchestrationOutcome {
        run,
        working_tree_used,
    })
}

fn execute_checkpoint(
    repository: &GitRepository,
    build_manager: &mut BuildManager,
    checkpoint: &ResolvedCheckpoint,
    request: &WorkerRequest,
    calibration: &mut Option<crate::measurement::TimerCalibration>,
) -> Result<CheckpointResult, OrchestratorError> {
    if checkpoint.name == WORKTREE_CHECKPOINT {
        return execute_worker(
            WorkerLocation {
                binary: std::env::current_exe()?,
                provenance: current_worktree_provenance(
                    &checkpoint.commit,
                    checkpoint.dirty_fingerprint.as_deref(),
                ),
            },
            checkpoint,
            request,
            calibration,
        );
    }
    match build_manager.ensure_built(repository.root(), &checkpoint.commit, None) {
        BuildOutcome::Ready(build) => execute_worker(
            WorkerLocation {
                binary: build.binary,
                provenance: build.provenance,
            },
            checkpoint,
            request,
            calibration,
        ),
        BuildOutcome::Unsupported(message) => Ok(unavailable(
            checkpoint,
            CheckpointStatus::Unsupported,
            message,
        )),
        BuildOutcome::Failed(message) => {
            Ok(unavailable(checkpoint, CheckpointStatus::Failed, message))
        }
    }
}

struct WorkerLocation {
    binary: PathBuf,
    provenance: BuildProvenance,
}

fn execute_worker(
    worker: WorkerLocation,
    checkpoint: &ResolvedCheckpoint,
    request: &WorkerRequest,
    calibration: &mut Option<crate::measurement::TimerCalibration>,
) -> Result<CheckpointResult, OrchestratorError> {
    let request_path = temporary_path("request");
    let response_path = temporary_path("response");
    let request_text = serde_json::to_string_pretty(request)
        .map_err(|error| OrchestratorError::Protocol(error.to_string()))?;
    if let Err(error) = fs::write(&request_path, request_text) {
        remove(&request_path);
        return Ok(unavailable(
            checkpoint,
            CheckpointStatus::Failed,
            format!("cannot write worker request: {error}"),
        ));
    }
    let output = Command::new(&worker.binary)
        .args([
            "worker",
            "--request",
            &request_path.to_string_lossy(),
            "--response",
            &response_path.to_string_lossy(),
        ])
        .output();
    let response = match output {
        Ok(output) if output.status.success() => fs::read_to_string(&response_path)
            .ok()
            .and_then(|text| serde_json::from_str::<WorkerResponse>(&text).ok()),
        Ok(output) => {
            remove(&request_path);
            remove(&response_path);
            return Ok(unavailable(
                checkpoint,
                CheckpointStatus::Failed,
                format!(
                    "worker failed with status {}: {}",
                    output.status,
                    compact(String::from_utf8_lossy(&output.stderr).trim())
                ),
            ));
        }
        Err(error) => {
            remove(&request_path);
            remove(&response_path);
            return Ok(unavailable(
                checkpoint,
                CheckpointStatus::Failed,
                format!("cannot execute worker {}: {error}", worker.binary.display()),
            ));
        }
    };
    remove(&request_path);
    remove(&response_path);
    let Some(response) = response else {
        return Ok(unavailable(
            checkpoint,
            CheckpointStatus::Failed,
            "worker response was missing or malformed".to_owned(),
        ));
    };
    if response.protocol_version != WORKER_PROTOCOL_VERSION {
        return Ok(unavailable(
            checkpoint,
            CheckpointStatus::Failed,
            format!(
                "worker protocol {} does not match orchestrator protocol {}",
                response.protocol_version, WORKER_PROTOCOL_VERSION
            ),
        ));
    }
    if response.identity.workload_registry_version != WORKLOAD_REGISTRY_VERSION
        || response.identity.measurement_implementation_version
            != MEASUREMENT_IMPLEMENTATION_VERSION
    {
        return Ok(unavailable(
            checkpoint,
            CheckpointStatus::Failed,
            "worker contract versions are incompatible".to_owned(),
        ));
    }
    if response.identity.revision.known && response.identity.revision.commit != checkpoint.commit {
        return Ok(unavailable(
            checkpoint,
            CheckpointStatus::Failed,
            format!(
                "worker was built from {}, expected {}",
                response.identity.revision.commit, checkpoint.commit
            ),
        ));
    }
    if worker.provenance.dirty_fingerprint.is_none()
        && response.identity.worker_fingerprint != worker.provenance.worker_fingerprint
    {
        return Ok(unavailable(
            checkpoint,
            CheckpointStatus::Failed,
            "worker executable fingerprint does not match the build cache entry".to_owned(),
        ));
    }
    if calibration.is_none() {
        *calibration = Some(response.calibration.clone());
    }
    if let Some(failure) = response.error {
        let status = match failure.kind {
            WorkerFailureKind::UnsupportedWorkload => CheckpointStatus::Unsupported,
            WorkerFailureKind::InvalidRequest | WorkerFailureKind::Internal => {
                CheckpointStatus::Failed
            }
        };
        return Ok(unavailable(checkpoint, status, failure.message));
    }
    let Some(measurement) = response.result else {
        return Ok(unavailable(
            checkpoint,
            CheckpointStatus::Failed,
            "worker returned neither a result nor an error".to_owned(),
        ));
    };
    Ok(CheckpointResult {
        name: checkpoint.name.clone(),
        git_reference: checkpoint.git_reference.clone(),
        resolved_commit: Some(checkpoint.commit.clone()),
        annotation: checkpoint.annotation.clone(),
        comment: checkpoint.comment.clone(),
        status: CheckpointStatus::Measured,
        provenance: Some(worker.provenance),
        measurement: Some(measurement),
        error: None,
    })
}

fn unavailable(
    checkpoint: &ResolvedCheckpoint,
    status: CheckpointStatus,
    message: String,
) -> CheckpointResult {
    CheckpointResult {
        name: checkpoint.name.clone(),
        git_reference: checkpoint.git_reference.clone(),
        resolved_commit: Some(checkpoint.commit.clone()),
        annotation: checkpoint.annotation.clone(),
        comment: checkpoint.comment.clone(),
        status,
        provenance: None,
        measurement: None,
        error: Some(message),
    }
}

fn resolve_checkpoints(
    repository: &GitRepository,
    head: &str,
    source_fingerprint: &str,
    selection: &CheckpointSelection,
    definition: &DiscoveredDefinition,
) -> Result<Vec<ResolvedCheckpoint>, OrchestratorError> {
    let mut resolved = Vec::new();
    match selection {
        CheckpointSelection::Declared => {
            for checkpoint in definition.definition.checkpoints_with_head() {
                resolved.push(resolve_one(repository, &checkpoint)?);
            }
        }
        CheckpointSelection::HeadOnly => {
            resolved.push(resolve_one(
                repository,
                &BenchmarkCheckpoint {
                    name: HEAD_CHECKPOINT.to_owned(),
                    git: HEAD_CHECKPOINT.to_owned(),
                    annotation: Some("current committed revision".to_owned()),
                    comment: None,
                },
            )?);
        }
        CheckpointSelection::Worktree => {
            resolved.push(worktree_checkpoint(head, source_fingerprint));
        }
        CheckpointSelection::Names(names) => {
            let available = definition.definition.checkpoints_with_head();
            for name in names {
                if name == WORKTREE_CHECKPOINT {
                    resolved.push(worktree_checkpoint(head, source_fingerprint));
                    continue;
                }
                let checkpoint = available
                    .iter()
                    .find(|checkpoint| &checkpoint.name == name)
                    .ok_or_else(|| OrchestratorError::UnknownCheckpoint(name.clone()))?;
                resolved.push(resolve_one(repository, checkpoint)?);
            }
        }
        CheckpointSelection::References(references) => {
            for reference in references {
                resolved.push(ResolvedCheckpoint {
                    name: sanitize_name(reference),
                    git_reference: reference.clone(),
                    commit: repository.resolve_commit(reference)?,
                    annotation: None,
                    comment: None,
                    dirty_fingerprint: None,
                });
            }
        }
        CheckpointSelection::BaseHead { base, head } => {
            for (name, reference) in [("BASE", base), ("HEAD", head)] {
                resolved.push(ResolvedCheckpoint {
                    name: name.to_owned(),
                    git_reference: reference.clone(),
                    commit: repository.resolve_commit(reference)?,
                    annotation: None,
                    comment: None,
                    dirty_fingerprint: None,
                });
            }
        }
    }
    Ok(resolved)
}

fn worktree_checkpoint(head: &str, source_fingerprint: &str) -> ResolvedCheckpoint {
    ResolvedCheckpoint {
        name: WORKTREE_CHECKPOINT.to_owned(),
        git_reference: "HEAD".to_owned(),
        commit: head.to_owned(),
        annotation: Some("current working tree, including uncommitted changes".to_owned()),
        comment: None,
        dirty_fingerprint: Some(source_fingerprint.to_owned()),
    }
}

fn resolve_one(
    repository: &GitRepository,
    checkpoint: &BenchmarkCheckpoint,
) -> Result<ResolvedCheckpoint, OrchestratorError> {
    Ok(ResolvedCheckpoint {
        name: checkpoint.name.clone(),
        git_reference: checkpoint.git.clone(),
        commit: repository.resolve_commit(&checkpoint.git)?,
        annotation: checkpoint.annotation.clone(),
        comment: checkpoint.comment.clone(),
        dirty_fingerprint: None,
    })
}

fn current_worktree_provenance(commit: &str, fingerprint: Option<&str>) -> BuildProvenance {
    BuildProvenance {
        base_commit: commit.to_owned(),
        dirty_fingerprint: fingerprint.map(str::to_owned),
        worker_fingerprint: worker_fingerprint(commit, fingerprint),
        worker_protocol_version: WORKER_PROTOCOL_VERSION,
        toolchain: None,
        target: Some(format!(
            "{}-{}",
            std::env::consts::ARCH,
            std::env::consts::OS
        )),
        profile: if cfg!(debug_assertions) {
            "debug".to_owned()
        } else {
            "release".to_owned()
        },
        features: Vec::new(),
    }
}

fn sanitize_name(reference: &str) -> String {
    reference
        .chars()
        .map(|character| {
            if character.is_ascii_alphanumeric() || "._-".contains(character) {
                character
            } else {
                '-'
            }
        })
        .collect()
}

fn temporary_path(kind: &str) -> PathBuf {
    std::env::temp_dir().join(format!(
        "boundless-benchmark-{kind}-{}-{}.json",
        std::process::id(),
        TEMP_COUNTER.fetch_add(1, Ordering::SeqCst)
    ))
}

fn remove(path: &Path) {
    let _ = fs::remove_file(path);
}

fn compact(message: &str) -> String {
    let collapsed = message.split_whitespace().collect::<Vec<_>>().join(" ");
    if collapsed.len() <= 300 {
        collapsed
    } else {
        format!("{}...", &collapsed[..collapsed.len().min(297)])
    }
}

/// A rejected orchestration request or unrecoverable infrastructure failure.
#[derive(Debug, Error)]
pub enum OrchestratorError {
    #[error("no benchmark definitions were supplied")]
    NoDefinitions,
    #[error("unknown checkpoint name: {0}")]
    UnknownCheckpoint(String),
    #[error("Git error: {0}")]
    Git(#[from] crate::git::GitError),
    #[error("definition error: {0}")]
    Definition(#[from] crate::definition::DefinitionError),
    #[error("environment error: {0}")]
    Environment(#[from] crate::environment::EnvironmentError),
    #[error("result validation failed: {0}")]
    Result(String),
    #[error("protocol error: {0}")]
    Protocol(String),
    #[error("filesystem error: {0}")]
    Io(#[from] std::io::Error),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sanitizes_reference_names() {
        assert_eq!(sanitize_name("feature/branch~1"), "feature-branch-1");
    }

    #[test]
    fn current_worktree_provenance_marks_dirty_source() {
        let provenance = current_worktree_provenance("abc", Some("fingerprint"));
        assert_eq!(provenance.dirty_fingerprint.as_deref(), Some("fingerprint"));
        assert_eq!(provenance.base_commit, "abc");
    }
}
