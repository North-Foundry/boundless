use std::{
    fs,
    process::{Command, Output},
};

/**
 * Run the executable in a private directory with an actual G-code file.
 */
fn simulate(dir: &std::path::Path, source: &str, options: &[&str]) -> Output {
    fs::write(dir.join("part.nc"), source).unwrap();
    Command::new(env!("CARGO_BIN_EXE_boundless"))
        .current_dir(dir)
        .args(["simulate", "part.nc"])
        .args(options)
        .output()
        .unwrap()
}

/**
 * Check standard modal changes, motion in the trace and settled coordinates.
 */
#[test]
fn executes_program() {
    let dir = tempfile::tempdir().unwrap();
    let result = simulate(
        dir.path(),
        "G90 G01 X1 U-1 F600\nG91 G01 X1",
        &["--axes=X,U", "--cycle-ms", "2", "--out", "logs/path.csv"],
    );
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    assert!(String::from_utf8_lossy(&result.stdout).contains("completed: X=2 U=-1"));
    let data = fs::read_to_string(dir.path().join("logs/path.csv")).unwrap();
    let mut lines = data.lines();
    assert_eq!(
        lines.next().unwrap(),
        "exchange,logical_time_ns,X.command.position,X.command.velocity,X.feedback.position,X.feedback.velocity,U.command.position,U.command.velocity,U.feedback.position,U.feedback.velocity"
    );
    let rows = lines
        .map(|line| {
            line.split(',')
                .map(|value| value.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    assert!(
        rows.iter()
            .any(|row| row[2] > 0. && row[2] < 1. && row[3] > 0. && row[4] == row[2])
    );
    assert!(
        rows.windows(2)
            .all(|pair| pair[1][0] == pair[0][0] + 1. && pair[1][1] == pair[0][1] + 2_000_000.)
    );
    assert_eq!(
        &rows.last().unwrap()[2..],
        &[2., 0., 2., 0., -1., 0., -1., 0.]
    );
}

/**
 * Fail without publishing a trace on compilation, execution or sizing errors.
 */
#[test]
fn unsuccessful_runs() {
    let dir = tempfile::tempdir().unwrap();
    for (source, timeout, message) in [
        ("G99", "1000", "compilation failed"),
        ("G04 P0.5", "1000", "execution"),
        ("G90 G01 X100 F600", "5", "timed out"),
        ("G01 X1 F600", "1000001", "trace"),
    ] {
        let result = simulate(
            dir.path(),
            source,
            &["--timeout-ms", timeout, "--out", "out.csv"],
        );
        assert!(!result.status.success());
        let error = String::from_utf8_lossy(&result.stderr);
        assert!(error.contains(message), "{error}");
        assert!(!dir.path().join("out.csv").exists());
    }
}

/**
 * Existing files require explicit replacement.
 */
#[test]
fn protects_existing_csv() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("out.csv");
    fs::write(&path, "previous").unwrap();
    let source = "G90 G01 X0.1 F600";
    assert!(
        !simulate(dir.path(), source, &["--out", "./part.nc", "--overwrite"])
            .status
            .success()
    );
    assert_eq!(
        fs::read_to_string(dir.path().join("part.nc")).unwrap(),
        source
    );
    assert!(
        !simulate(dir.path(), source, &["--out", "out.csv"])
            .status
            .success()
    );
    assert_eq!(fs::read_to_string(&path).unwrap(), "previous");
    assert!(
        simulate(dir.path(), source, &["--out", "out.csv", "--overwrite"])
            .status
            .success()
    );
    assert!(fs::read_to_string(path).unwrap().starts_with("exchange,"));
}
