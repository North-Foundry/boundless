use serde_json::Value;
use std::process::Command;

/**
 * Run the executable with the supplied arguments and return its process result.
 */
fn run(arguments: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_boundless"))
        .args(arguments)
        .output()
        .expect("run boundless CLI")
}

/**
 * Confirm the 3D reference movement produces the reference trace data.
 */
#[test]
fn exports_three_dimensional_reference_trace() {
    let directory = tempfile::tempdir().expect("create temporary directory");
    let csv_path = directory.path().join("linear.csv");
    let result = run(&[
        "simulate",
        "linear",
        "--axes",
        "X,Y,Z",
        "--from",
        "0,0,0",
        "--to",
        "10,20,30",
        "--duration-ms",
        "2000",
        "--cycle-us",
        "1000",
        "--output",
        csv_path.to_str().unwrap(),
    ]);
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let metadata: Value =
        serde_json::from_slice(&std::fs::read(directory.path().join("linear.meta.json")).unwrap())
            .unwrap();
    assert_eq!(metadata["duration_ns"], 2_000_000_000_u64);
    assert_eq!(metadata["cycle_time_ns"], 1_000_000_u64);
    assert_eq!(metadata["movement_count"], 1);
    assert_eq!(metadata["sample_count"], 2001);
    let csv = std::fs::read_to_string(csv_path).unwrap();
    let mut rows = csv.lines();
    assert_eq!(
        rows.next(),
        Some(
            "sample,time_ns,movement_index,X.position,Y.position,Z.position,X.velocity,Y.velocity,Z.velocity,path.velocity"
        )
    );
    assert_eq!(rows.next(), Some("0,0,,0,0,0,,,,"));
    assert_eq!(rows.last(), Some("2000,2000000000,0,10,20,30,,,,"));
    assert!(String::from_utf8_lossy(&result.stdout).contains("Final position:     X10 Y20 Z30"));
}

/**
 * Confirm separate negative and decimal coordinate arguments are accepted.
 */
#[test]
fn accepts_negative_decimal_coordinates_as_separate_values() {
    let directory = tempfile::tempdir().expect("create temporary directory");
    let result = run(&[
        "simulate",
        "linear",
        "--axes=A,B",
        "--from",
        "-1.25,2.5",
        "--to=-3.75,4.125",
        "--duration-ms=1",
        "--cycle-us=1",
        "--output",
        directory.path().join("coords.csv").to_str().unwrap(),
    ]);
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    assert!(String::from_utf8_lossy(&result.stdout).contains("Final position:     A-3.75 B4.125"));
}
