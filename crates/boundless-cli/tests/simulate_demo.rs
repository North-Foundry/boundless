use serde_json::Value;
use std::process::Command;

/**
 * Verify the demo writes a complete three-axis trace and metadata file.
 */
#[test]
fn demo_exports_multiple_movements() {
    let directory = tempfile::tempdir().expect("create temporary directory");
    let csv_path = directory.path().join("demo.csv");
    let result = Command::new(env!("CARGO_BIN_EXE_boundless"))
        .args(["simulate", "demo", "--output", csv_path.to_str().unwrap()])
        .output()
        .expect("run boundless CLI");
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    assert!(!String::from_utf8_lossy(&result.stdout).contains("Path length:"));
    let metadata: Value =
        serde_json::from_slice(&std::fs::read(directory.path().join("demo.meta.json")).unwrap())
            .unwrap();
    assert_eq!(metadata["movement_count"], 3);
    assert!(metadata["sample_count"].as_u64().unwrap() > 1);
    assert!(std::fs::read_to_string(csv_path).unwrap().lines().count() > 2);
}
