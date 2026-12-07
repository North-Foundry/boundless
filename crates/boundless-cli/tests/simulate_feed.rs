use std::process::Command;

/**
 * Run the executable with the supplied arguments and capture both output streams.
 */
fn run(arguments: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_boundless"))
        .args(arguments)
        .output()
        .expect("run boundless CLI")
}

/**
 * Confirm feed programming is planned and reported from the generated trace.
 */
#[test]
fn plans_feed_programmed_linear_movement() {
    let directory = tempfile::tempdir().expect("create temporary directory");
    let result = run(&[
        "simulate",
        "linear",
        "--axes",
        "X,Y",
        "--from",
        "0,0",
        "--to",
        "3,4",
        "--feed",
        "300",
        "--feed-unit",
        "mm/min",
        "--cycle-us",
        "1000",
        "--output",
        directory.path().join("feed.csv").to_str().unwrap(),
    ]);
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let summary = String::from_utf8_lossy(&result.stdout);
    assert!(summary.contains("Requested feed:     300 mm/min"));
    assert!(summary.contains("Path length:        5 mm"));
    assert!(summary.contains("Effective duration: 1 s"));
    assert!(summary.contains("Effective path feed: 5 mm/s"));
    assert!(summary.contains("Samples:            1001"));
}

/**
 * Accept the alternate supported linear feed unit.
 */
#[test]
fn accepts_millimeters_per_second() {
    let directory = tempfile::tempdir().expect("create temporary directory");
    let result = run(&[
        "simulate",
        "linear",
        "--axes=X",
        "--from=0",
        "--to=1",
        "--feed=1",
        "--feed-unit=mm/s",
        "--cycle-us=1000",
        "--output",
        directory.path().join("feed.csv").to_str().unwrap(),
    ]);
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    assert!(String::from_utf8_lossy(&result.stdout).contains("Requested feed:     1 mm/s"));
}

/**
 * Reject missing, conflicting, or incomplete timing mode arguments.
 */
#[test]
fn validates_programming_mode_arguments() {
    for (extra, expected) in [
        (&[][..], "provide exactly one"),
        (
            &["--duration-ms", "1", "--feed", "1", "--feed-unit", "mm/s"][..],
            "mutually exclusive",
        ),
        (&["--feed-unit", "mm/s"][..], "requires feed programming"),
        (
            &["--duration-ms", "1", "--feed-unit", "mm/s"][..],
            "requires feed programming",
        ),
        (&["--feed", "1"][..], "requires `--feed-unit`"),
    ] {
        let directory = tempfile::tempdir().expect("create temporary directory");
        let output_path = directory.path().join("invalid.csv");
        let mut arguments = vec![
            "simulate", "linear", "--axes", "X", "--from", "0", "--to", "1",
        ];
        arguments.extend_from_slice(extra);
        arguments.extend_from_slice(&[
            "--cycle-us",
            "1",
            "--output",
            output_path.to_str().unwrap(),
        ]);
        let result = run(&arguments);
        assert!(!result.status.success());
        assert!(
            String::from_utf8_lossy(&result.stderr).contains(expected),
            "expected {expected:?}, got {}",
            String::from_utf8_lossy(&result.stderr)
        );
    }
}

/**
 * Reject unsupported units, angular feeds on linear axes, and invalid feed values.
 */
#[test]
fn validates_feed_unit_and_value() {
    for (unit, value, expected) in [
        ("mm/hour", "1", "invalid feed unit"),
        ("deg/min", "1", "incompatible with the linear axes"),
        ("deg/s", "1", "incompatible with the linear axes"),
        ("mm/min", "0", "invalid `--feed` value"),
        ("mm/min", "-1", "invalid `--feed` value"),
        ("mm/min", "NaN", "invalid `--feed` value"),
        ("mm/min", "inf", "invalid `--feed` value"),
    ] {
        let directory = tempfile::tempdir().expect("create temporary directory");
        let result = run(&[
            "simulate",
            "linear",
            "--axes=X",
            "--from=0",
            "--to=1",
            "--feed",
            value,
            "--feed-unit",
            unit,
            "--cycle-us=1",
            "--output",
            directory.path().join("invalid.csv").to_str().unwrap(),
        ]);
        assert!(!result.status.success(), "accepted {value} {unit}");
        assert!(
            String::from_utf8_lossy(&result.stderr).contains(expected),
            "expected {expected:?}, got {}",
            String::from_utf8_lossy(&result.stderr)
        );
    }
}

/**
 * Reject feed programming when the linear path has no measurable length.
 */
#[test]
fn rejects_zero_length_feed_movement() {
    let directory = tempfile::tempdir().expect("create temporary directory");
    let result = run(&[
        "simulate",
        "linear",
        "--axes=X",
        "--from=2",
        "--to=2",
        "--feed=1",
        "--feed-unit=mm/s",
        "--cycle-us=1000",
        "--output",
        directory.path().join("stationary.csv").to_str().unwrap(),
    ]);
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("zero-length movement"));
}

/**
 * Report a planning overflow before creating any output files.
 */
#[test]
fn rejects_unrepresentable_feed_duration() {
    let directory = tempfile::tempdir().unwrap();
    let output_path = directory.path().join("overflow.csv");
    let result = run(&[
        "simulate",
        "linear",
        "--axes=X",
        "--from=0",
        "--to=1",
        "--feed=1e-300",
        "--feed-unit=mm/s",
        "--cycle-us=1000",
        "--output",
        output_path.to_str().unwrap(),
    ]);
    assert!(!result.status.success());
    assert!(
        String::from_utf8_lossy(&result.stderr)
            .contains("duration is outside the representable range")
    );
    assert!(!output_path.exists());
    assert!(!output_path.with_extension("meta.json").exists());
}
