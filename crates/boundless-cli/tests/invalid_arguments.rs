use std::process::Command;

/**
 * Invoke the CLI and capture its output for invalid-input assertions.
 */
fn run(arguments: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_boundless"))
        .args(arguments)
        .output()
        .expect("run boundless CLI")
}

/**
 * Reject mismatched axis and coordinate dimensions with a clear error.
 */
#[test]
fn rejects_dimension_mismatch() {
    let result = run(&[
        "simulate",
        "linear",
        "--axes",
        "X,Y",
        "--from",
        "0",
        "--to",
        "1,2",
        "--duration-ms",
        "1",
        "--cycle-us",
        "1",
        "--output",
        "trace.csv",
    ]);
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("same number of values"));
}

/**
 * Reject an existing CSV or companion metadata file unless overwrite is set.
 */
#[test]
fn refuses_to_overwrite_either_output_file_by_default() {
    let directory = tempfile::tempdir().expect("create temporary directory");
    let output = directory.path().join("trace.csv");
    std::fs::write(directory.path().join("trace.meta.json"), "keep").unwrap();
    let result = run(&[
        "simulate",
        "linear",
        "--axes",
        "X",
        "--from",
        "0",
        "--to",
        "1",
        "--duration-ms",
        "1",
        "--cycle-us",
        "1",
        "--output",
        output.to_str().unwrap(),
    ]);
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("--overwrite"));
    assert_eq!(
        std::fs::read_to_string(directory.path().join("trace.meta.json")).unwrap(),
        "keep"
    );
}

/**
 * Reject malformed numbers and return a nonzero process status.
 */
#[test]
fn rejects_invalid_numeric_arguments() {
    let result = run(&[
        "simulate",
        "linear",
        "--axes",
        "X",
        "--from",
        "0",
        "--to",
        "NaN",
        "--duration-ms",
        "1",
        "--cycle-us",
        "1",
        "--output",
        "trace.csv",
    ]);
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("finite"));
}

/**
 * Verify top-level discovery flags and help for each supported mode.
 */
#[test]
fn displays_help_and_version() {
    for arguments in [
        &["--help"][..],
        &["simulate", "--help"][..],
        &["simulate", "demo", "--help"][..],
        &["simulate", "linear", "--help"][..],
    ] {
        let output = Command::new(env!("CARGO_BIN_EXE_boundless"))
            .args(arguments)
            .output()
            .unwrap();
        assert!(output.status.success());
        assert!(String::from_utf8_lossy(&output.stdout).contains("--duration-ms"));
    }
    let output = Command::new(env!("CARGO_BIN_EXE_boundless"))
        .arg("--version")
        .output()
        .unwrap();
    assert!(output.status.success());
    assert_eq!(
        String::from_utf8_lossy(&output.stdout).trim(),
        concat!("boundless ", env!("CARGO_PKG_VERSION"))
    );
}
