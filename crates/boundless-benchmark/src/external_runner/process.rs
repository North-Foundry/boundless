use std::fs::{self, File};
use std::path::Path;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use crate::external::ExternalRequest;
use crate::worktree::reserve_temporary_directory;

const MAX_DIAGNOSTIC_CHARS: usize = 4_000;

pub(super) enum ProcessOutcome {
    Output {
        status: std::process::ExitStatus,
        response: Option<String>,
        stdout: String,
        stderr: String,
        duration_ns: u64,
        cleanup_error: Option<String>,
    },
    Timeout {
        duration_ns: u64,
        cleanup_error: Option<String>,
    },
    SpawnFailed {
        message: String,
    },
}

pub(super) fn run_process(
    binary: &Path,
    request: &ExternalRequest,
    timeout_ms: u64,
    env_overrides: &[(String, String)],
) -> ProcessOutcome {
    let directory = match reserve_temporary_directory() {
        Ok(path) => path,
        Err(message) => return ProcessOutcome::SpawnFailed { message },
    };
    let request_path = directory.join("request.json");
    let response_path = directory.join("response.json");
    let stdout_path = directory.join("stdout.log");
    let stderr_path = directory.join("stderr.log");
    let request_text = match serde_json::to_string_pretty(request) {
        Ok(text) => text,
        Err(error) => {
            let _ = fs::remove_dir_all(&directory);
            return ProcessOutcome::SpawnFailed {
                message: format!("cannot serialize worker request: {error}"),
            };
        }
    };
    if let Err(error) = fs::write(&request_path, request_text) {
        let _ = fs::remove_dir_all(&directory);
        return ProcessOutcome::SpawnFailed {
            message: format!("cannot write worker request: {error}"),
        };
    }
    let stdout_file = match File::create(&stdout_path) {
        Ok(file) => file,
        Err(error) => {
            let _ = fs::remove_dir_all(&directory);
            return ProcessOutcome::SpawnFailed {
                message: format!("cannot create worker stdout capture: {error}"),
            };
        }
    };
    let stderr_file = match File::create(&stderr_path) {
        Ok(file) => file,
        Err(error) => {
            let _ = fs::remove_dir_all(&directory);
            return ProcessOutcome::SpawnFailed {
                message: format!("cannot create worker stderr capture: {error}"),
            };
        }
    };
    let mut command = Command::new(binary);
    command
        .arg("--request")
        .arg(&request_path)
        .arg("--response")
        .arg(&response_path)
        .stdin(Stdio::null())
        .stdout(Stdio::from(stdout_file))
        .stderr(Stdio::from(stderr_file));
    apply_env(&mut command, env_overrides);
    let start = Instant::now();
    let mut child = match command.spawn() {
        Ok(child) => child,
        Err(error) => {
            let _ = fs::remove_dir_all(&directory);
            return ProcessOutcome::SpawnFailed {
                message: format!(
                    "cannot start benchmark executable {}: {error}",
                    binary.display()
                ),
            };
        }
    };
    let timeout = Duration::from_millis(timeout_ms.max(1));
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break Some(status),
            Ok(None) if start.elapsed() >= timeout => {
                let _ = child.kill();
                let _ = child.wait();
                break None;
            }
            Ok(None) => std::thread::sleep(Duration::from_millis(5)),
            Err(_) => {
                let _ = child.kill();
                let _ = child.wait();
                break None;
            }
        }
    };
    let duration_ns = duration_ns(start.elapsed());
    let stdout = fs::read_to_string(&stdout_path).unwrap_or_default();
    let stderr = fs::read_to_string(&stderr_path).unwrap_or_default();
    let response = fs::read_to_string(&response_path).ok();
    let cleanup_error = match fs::remove_dir_all(&directory) {
        Ok(()) if !directory.exists() => None,
        Ok(()) => Some(format!(
            "worker temporary directory still exists: {}",
            directory.display()
        )),
        Err(error) => Some(format!(
            "cannot remove worker temporary directory {}: {error}",
            directory.display()
        )),
    };
    match status {
        Some(status) => ProcessOutcome::Output {
            status,
            response,
            stdout,
            stderr,
            duration_ns,
            cleanup_error,
        },
        None => ProcessOutcome::Timeout {
            duration_ns,
            cleanup_error,
        },
    }
}

pub(super) fn apply_env(command: &mut Command, overrides: &[(String, String)]) {
    for (name, value) in overrides {
        command.env(name, value);
    }
}

pub(super) fn combine_diagnostics(
    stderr: &str,
    stdout: &str,
    response: Option<&str>,
) -> Option<String> {
    let mut combined = String::new();
    if !stderr.trim().is_empty() {
        combined.push_str(stderr);
    }
    if !stdout.trim().is_empty() {
        if !combined.is_empty() {
            combined.push('\n');
        }
        combined.push_str(stdout);
    }
    if let Some(response) = response
        && combined.trim().is_empty()
    {
        combined.push_str(response);
    }
    (!combined.trim().is_empty()).then(|| truncate_diagnostics(&combined))
}

pub(super) fn truncate_diagnostics(value: &str) -> String {
    let trimmed = value.trim();
    if trimmed.chars().count() <= MAX_DIAGNOSTIC_CHARS {
        trimmed.to_owned()
    } else {
        let start = trimmed.chars().count() - MAX_DIAGNOSTIC_CHARS;
        format!("...{}", trimmed.chars().skip(start).collect::<String>())
    }
}

pub(super) fn duration_ns(duration: Duration) -> u64 {
    u64::try_from(duration.as_nanos()).unwrap_or(u64::MAX)
}
