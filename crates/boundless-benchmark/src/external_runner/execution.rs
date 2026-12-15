use std::collections::BTreeMap;

use crate::blb::BlbDefinition;
use crate::external::{
    ExternalFailureKind, ExternalRequest, ExternalResponse, MEASUREMENT_METHODOLOGY_VERSION,
    ResultStatus,
};
use crate::git::GitRepository;
use crate::metadata::BuildMetadata;
use crate::report::{CheckpointError, ErrorKind, ReportCheckpoint, ReportCheckpointStatus};
use crate::settings::WorkloadSettings;

use super::builder::{ExternalBuildManager, ExternalBuildOutcome};
use super::process::{ProcessOutcome, combine_diagnostics, run_process};
use super::{ResolvedTarget, RunnerError};

#[allow(clippy::too_many_arguments)]
pub(super) fn execute_target(
    repository: &GitRepository,
    definition: &BlbDefinition,
    implementation_source: &str,
    target: &ResolvedTarget,
    request: &ExternalRequest,
    settings: &WorkloadSettings,
    timeout_ms: u64,
    builds: &mut ExternalBuildManager,
    current_dirty: &bool,
    current_dirty_paths: &[String],
) -> Result<ReportCheckpoint, RunnerError> {
    let source_clean = !target.use_worktree || !*current_dirty;
    let source_dirty_paths = if target.use_worktree && *current_dirty {
        current_dirty_paths.to_vec()
    } else {
        Vec::new()
    };
    let Some(commit) = target.commit.clone() else {
        return Ok(failed_checkpoint(
            target,
            source_clean,
            source_dirty_paths,
            ReportCheckpointStatus::Failed,
            CheckpointError::new(
                ErrorKind::Incompatible,
                target
                    .resolution_error
                    .clone()
                    .unwrap_or_else(|| "Git reference could not be resolved".to_owned()),
            ),
            None,
            None,
            None,
        ));
    };
    let build_outcome = builds.ensure_built(
        repository,
        definition,
        implementation_source,
        &commit,
        target.use_worktree,
    );
    let build = match build_outcome {
        ExternalBuildOutcome::Ready(build) => *build,
        ExternalBuildOutcome::Unsupported(message) => {
            return Ok(failed_checkpoint(
                target,
                source_clean,
                source_dirty_paths,
                ReportCheckpointStatus::Unsupported,
                CheckpointError::new(ErrorKind::Unsupported, message),
                None,
                None,
                None,
            ));
        }
        ExternalBuildOutcome::Incompatible(message, diagnostics) => {
            return Ok(failed_checkpoint(
                target,
                source_clean,
                source_dirty_paths,
                ReportCheckpointStatus::Incompatible,
                CheckpointError::new(ErrorKind::Incompatible, message)
                    .with_diagnostics(diagnostics),
                None,
                None,
                None,
            ));
        }
        ExternalBuildOutcome::Failed(message, diagnostics) => {
            return Ok(failed_checkpoint(
                target,
                source_clean,
                source_dirty_paths,
                ReportCheckpointStatus::Failed,
                CheckpointError::new(ErrorKind::Build, message).with_diagnostics(diagnostics),
                None,
                None,
                None,
            ));
        }
    };
    let process = run_process(&build.binary, request, timeout_ms, &builds.env_overrides);
    let mut details = build.details.clone();
    let mut checkpoint = match process {
        ProcessOutcome::Output {
            status,
            response,
            stdout,
            stderr,
            duration_ns,
            cleanup_error,
        } => {
            let exit_code = status.code();
            if let Some(cleanup_error) = cleanup_error {
                details.insert("process_cleanup_error".to_owned(), cleanup_error);
            }
            if !status.success() {
                let kind = if exit_code.is_none() {
                    ErrorKind::Crash
                } else {
                    ErrorKind::Infrastructure
                };
                let diagnostic = combine_diagnostics(&stderr, &stdout, response.as_deref());
                failed_checkpoint(
                    target,
                    source_clean,
                    source_dirty_paths,
                    ReportCheckpointStatus::Failed,
                    CheckpointError::new(
                        kind,
                        if exit_code.is_none() {
                            "benchmark process terminated by signal".to_owned()
                        } else {
                            format!("benchmark process exited with status {status}")
                        },
                    )
                    .with_diagnostics(diagnostic),
                    Some(build.metadata.clone()),
                    Some(duration_ns),
                    exit_code,
                )
            } else {
                let Some(response_text) = response else {
                    return Ok(failed_checkpoint(
                        target,
                        source_clean,
                        source_dirty_paths,
                        ReportCheckpointStatus::Failed,
                        CheckpointError::new(
                            ErrorKind::Protocol,
                            "benchmark process succeeded without writing a response",
                        )
                        .with_diagnostics(combine_diagnostics(&stderr, &stdout, None)),
                        Some(build.metadata.clone()),
                        Some(duration_ns),
                        exit_code,
                    ));
                };
                interpret_response(
                    &response_text,
                    request,
                    target,
                    source_clean,
                    source_dirty_paths,
                    Some(build.metadata.clone()),
                    duration_ns,
                    exit_code,
                )
            }
        }
        ProcessOutcome::Timeout {
            duration_ns,
            cleanup_error,
        } => failed_checkpoint(
            target,
            source_clean,
            source_dirty_paths,
            ReportCheckpointStatus::Failed,
            CheckpointError::new(
                ErrorKind::Timeout,
                format!("benchmark process exceeded {timeout_ms} ms timeout"),
            )
            .with_diagnostics(cleanup_error),
            Some(build.metadata.clone()),
            Some(duration_ns),
            None,
        ),
        ProcessOutcome::SpawnFailed { message } => failed_checkpoint(
            target,
            source_clean,
            source_dirty_paths,
            ReportCheckpointStatus::Failed,
            CheckpointError::new(ErrorKind::Infrastructure, message),
            Some(build.metadata.clone()),
            None,
            None,
        ),
    };
    checkpoint.build_duration_ns = Some(build.build_duration_ns);
    for (key, value) in details {
        checkpoint.details.insert(key, value);
    }
    let _ = settings;
    Ok(checkpoint)
}

#[allow(clippy::too_many_arguments)]
fn interpret_response(
    response_text: &str,
    request: &ExternalRequest,
    target: &ResolvedTarget,
    source_clean: bool,
    source_dirty_paths: Vec<String>,
    build: Option<BuildMetadata>,
    runner_duration_ns: u64,
    exit_code: Option<i32>,
) -> ReportCheckpoint {
    let response: ExternalResponse = match serde_json::from_str(response_text) {
        Ok(response) => response,
        Err(error) => {
            return failed_checkpoint(
                target,
                source_clean,
                source_dirty_paths,
                ReportCheckpointStatus::Failed,
                CheckpointError::new(
                    ErrorKind::Protocol,
                    format!("worker response is invalid JSON: {error}"),
                ),
                build,
                Some(runner_duration_ns),
                exit_code,
            );
        }
    };
    if let Err(error) = response.validate() {
        return failed_checkpoint(
            target,
            source_clean,
            source_dirty_paths,
            ReportCheckpointStatus::Failed,
            CheckpointError::new(ErrorKind::Protocol, error.to_string()),
            build,
            Some(runner_duration_ns),
            exit_code,
        );
    }
    if response.identity.benchmark_id != request.benchmark_id
        || response.identity.benchmark_version != request.benchmark_version
        || response.identity.implementation_version != request.implementation_version
        || response.identity.methodology_version != MEASUREMENT_METHODOLOGY_VERSION
    {
        return failed_checkpoint(
            target,
            source_clean,
            source_dirty_paths,
            ReportCheckpointStatus::Failed,
            CheckpointError::new(
                ErrorKind::Incompatible,
                "worker benchmark identity or methodology version does not match the request",
            ),
            build,
            Some(runner_duration_ns),
            exit_code,
        );
    }
    if let Some(failure) = response.error {
        let (status, kind) = match failure.kind {
            ExternalFailureKind::UnsupportedBenchmark => {
                (ReportCheckpointStatus::Unsupported, ErrorKind::Unsupported)
            }
            ExternalFailureKind::InvalidRequest => {
                (ReportCheckpointStatus::Failed, ErrorKind::Request)
            }
            ExternalFailureKind::Internal => {
                (ReportCheckpointStatus::Failed, ErrorKind::Infrastructure)
            }
        };
        let mut checkpoint = failed_checkpoint(
            target,
            source_clean,
            source_dirty_paths,
            status,
            CheckpointError::new(kind, failure.message),
            build,
            Some(runner_duration_ns),
            exit_code,
        );
        checkpoint.calibration = Some(response.calibration);
        return checkpoint;
    }
    let Some(result) = response.result else {
        return failed_checkpoint(
            target,
            source_clean,
            source_dirty_paths,
            ReportCheckpointStatus::Failed,
            CheckpointError::new(
                ErrorKind::Protocol,
                "worker response contains neither result nor error",
            ),
            build,
            Some(runner_duration_ns),
            exit_code,
        );
    };
    let benchmark_status = result.status;
    let mut response_details = result.details;
    response_details.insert(
        "response_toolkit_version".to_owned(),
        response.identity.toolkit_version.clone(),
    );
    response_details.insert(
        "response_toolkit_commit".to_owned(),
        response
            .identity
            .toolkit_commit
            .clone()
            .unwrap_or_else(|| "unavailable".to_owned()),
    );
    response_details.insert(
        "response_toolkit_fingerprint".to_owned(),
        response
            .identity
            .toolkit_fingerprint
            .clone()
            .unwrap_or_else(|| "unavailable".to_owned()),
    );
    response_details.insert(
        "response_methodology_version".to_owned(),
        response.identity.methodology_version.to_string(),
    );
    response_details.insert(
        "response_methodology_fingerprint".to_owned(),
        response.identity.methodology_fingerprint.clone(),
    );
    if result.status == ResultStatus::Failed {
        let mut checkpoint = failed_checkpoint(
            target,
            source_clean,
            source_dirty_paths,
            ReportCheckpointStatus::Failed,
            CheckpointError::new(
                ErrorKind::Correctness,
                result
                    .error
                    .clone()
                    .unwrap_or_else(|| "benchmark reported failure".to_owned()),
            ),
            build,
            Some(runner_duration_ns),
            exit_code,
        );
        checkpoint.benchmark_status = Some(ResultStatus::Failed);
        checkpoint.metrics = result.metrics;
        checkpoint.notes = result.notes;
        checkpoint.details = response_details;
        checkpoint.calibration = Some(response.calibration);
        return checkpoint;
    }
    ReportCheckpoint {
        name: target.name.clone(),
        git_reference: target.git_reference.clone(),
        resolved_commit: target.commit.clone(),
        description: target.description.clone(),
        status: ReportCheckpointStatus::Measured,
        benchmark_status: Some(benchmark_status),
        source_clean,
        source_dirty_paths,
        build,
        calibration: Some(response.calibration),
        runner_duration_ns: Some(runner_duration_ns),
        build_duration_ns: None,
        process_exit_code: exit_code,
        metrics: result.metrics,
        notes: result.notes,
        details: response_details,
        error: None,
    }
}

#[allow(clippy::too_many_arguments)]
fn failed_checkpoint(
    target: &ResolvedTarget,
    source_clean: bool,
    source_dirty_paths: Vec<String>,
    status: ReportCheckpointStatus,
    error: CheckpointError,
    build: Option<BuildMetadata>,
    runner_duration_ns: Option<u64>,
    process_exit_code: Option<i32>,
) -> ReportCheckpoint {
    ReportCheckpoint {
        name: target.name.clone(),
        git_reference: target.git_reference.clone(),
        resolved_commit: target.commit.clone(),
        description: target.description.clone(),
        status,
        benchmark_status: None,
        source_clean,
        source_dirty_paths,
        build,
        calibration: None,
        runner_duration_ns,
        build_duration_ns: None,
        process_exit_code,
        metrics: Vec::new(),
        notes: Vec::new(),
        details: BTreeMap::new(),
        error: Some(error),
    }
}
