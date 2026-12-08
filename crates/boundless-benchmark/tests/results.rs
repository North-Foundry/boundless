mod support;

use boundless_benchmark::results::{BenchmarkRun, ResultError, SCHEMA_VERSION};
use support::{definition, measurement, run};

#[test]
fn canonical_run_round_trips() {
    let run = run(
        "run-round-trip",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let json = run.to_json_pretty().expect("serialize");
    let decoded = BenchmarkRun::from_json_str(&json).expect("deserialize");
    assert_eq!(decoded, run);
}

#[test]
fn rejects_unsupported_schema_version() {
    let run = run(
        "run-schema",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let mut value = serde_json::to_value(&run).expect("json");
    value["schema_version"] = serde_json::json!(SCHEMA_VERSION + 1);
    let error = BenchmarkRun::from_json_str(&value.to_string()).expect_err("unsupported");
    assert!(matches!(error, ResultError::UnsupportedSchema(_)));
}

#[test]
fn rejects_invalid_latency_metric() {
    let run = run(
        "run-invalid",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    let mut value = serde_json::to_value(&run).expect("json");
    value["definitions"][0]["checkpoints"][0]["measurement"]["latency"]["sample_count"] =
        serde_json::json!(1);
    let error = BenchmarkRun::from_json_str(&value.to_string()).expect_err("invalid");
    assert!(matches!(
        error,
        ResultError::InvalidMetric(_) | ResultError::InconsistentCounts(_)
    ));
}

#[test]
fn rejects_duplicate_definitions() {
    let measurement = measurement("mathematics.vector", 1_000, 3, 2_000_000.0);
    let definition = definition(measurement);
    let mut run = run("run-duplicate", definition.clone());
    run.definitions.push(definition);
    assert!(matches!(
        run.validate(),
        Err(ResultError::DuplicateDefinition(_))
    ));
}

#[test]
fn accepts_sha1_and_sha256_revisions() {
    let mut sha1 = run(
        "run-sha1",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    sha1.orchestrator_revision.object_format = Some("sha1".to_owned());
    sha1.validate().expect("sha1");
    let mut sha256 = sha1.clone();
    sha256.orchestrator_revision.commit = "a".repeat(64);
    sha256.orchestrator_revision.object_format = Some("sha256".to_owned());
    sha256.validate().expect("sha256");
}

#[test]
fn accepts_missing_optional_metadata() {
    let mut run = run(
        "run-optional",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    run.calibration = None;
    run.definitions[0].checkpoints[0].annotation = None;
    run.definitions[0].checkpoints[0].comment = None;
    run.definitions[0].checkpoints[0]
        .measurement
        .as_mut()
        .unwrap()
        .workload = None;
    let json = run.to_json_pretty().expect("serialize");
    BenchmarkRun::from_json_str(&json).expect("round trip");
}
