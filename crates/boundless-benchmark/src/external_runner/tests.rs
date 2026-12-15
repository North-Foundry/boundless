use std::fs;
use std::path::{Path, PathBuf};

use crate::external::{EXTERNAL_PROTOCOL_VERSION, ExternalRequest};
use crate::metric::MetricMode;
use crate::settings::{BenchmarkParameters, WorkloadSettings};

use super::builder::is_build_incompatibility;
use super::process::{ProcessOutcome, run_process};

fn sample_request() -> ExternalRequest {
    ExternalRequest {
        protocol_version: EXTERNAL_PROTOCOL_VERSION,
        benchmark_id: "demo:bench".to_owned(),
        benchmark_version: 1,
        implementation_version: 1,
        parameters: BenchmarkParameters::new(),
        settings: WorkloadSettings {
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 1_000_000,
            warmup_operations: 1,
            iterations: 2,
            repetitions: 1,
            batch_size: 1,
            seed: 1,
            max_workload_duration_ns: 60_000_000_000,
            max_samples: 3,
            sampling_budget_ns: 1_000_000_000,
            relative_sample_error: 0.05,
        },
        modes: vec![MetricMode::Latency],
    }
}

#[cfg(unix)]
fn executable_script(directory: &Path, name: &str, body: &str) -> PathBuf {
    use std::os::unix::fs::PermissionsExt as _;
    let path = directory.join(name);
    fs::write(&path, body).expect("script");
    let mut permissions = fs::metadata(&path).expect("metadata").permissions();
    permissions.set_mode(0o755);
    fs::set_permissions(&path, permissions).expect("permissions");
    path
}

#[cfg(unix)]
#[test]
fn process_timeout_is_enforced_and_crash_exit_is_reported() {
    let directory = tempfile::tempdir().expect("tempdir");
    let request = sample_request();
    let slow = executable_script(directory.path(), "slow.sh", "#!/bin/sh\nsleep 5\n");
    let outcome = run_process(&slow, &request, 50, &[]);
    assert!(matches!(outcome, ProcessOutcome::Timeout { .. }));

    let crash = executable_script(directory.path(), "crash.sh", "#!/bin/sh\nexit 7\n");
    match run_process(&crash, &request, 500, &[]) {
        ProcessOutcome::Output { status, .. } => {
            assert_eq!(status.code(), Some(7));
        }
        _ => panic!("expected non-success process output"),
    }
}

#[test]
fn rust_api_compile_errors_are_classified_as_incompatible() {
    assert!(is_build_incompatibility(
        "error[E0599]: no method named `observe` found for struct `Registry`"
    ));
    assert!(is_build_incompatibility(
        "error: could not compile `boundless-benchmark-harness`"
    ));
    assert!(!is_build_incompatibility(
        "error: failed to select a version for the requirement `serde`"
    ));
}
