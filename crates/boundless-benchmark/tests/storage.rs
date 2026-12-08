mod support;

use boundless_benchmark::storage::{RunStore, StorageError};
use support::{definition, measurement, run};

#[test]
fn preserves_multiple_runs_for_one_commit() {
    let directory = tempfile::tempdir().expect("tempdir");
    let store = RunStore::new(directory.path());
    let first = store
        .save_run(&run(
            "run-one",
            definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
        ))
        .expect("first");
    let second = store
        .save_run(&run(
            "run-two",
            definition(measurement("mathematics.vector", 1_100, 3, 1_900_000.0)),
        ))
        .expect("second");
    assert_ne!(first.path, second.path);
    assert_eq!(store.list_runs().expect("list").len(), 2);
}

#[test]
fn prevents_silent_overwrites() {
    let directory = tempfile::tempdir().expect("tempdir");
    let store = RunStore::new(directory.path());
    let run = run(
        "run-once",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    store.save_run(&run).expect("first");
    assert!(matches!(
        store.save_run(&run),
        Err(StorageError::AlreadyExists(_))
    ));
}

#[test]
fn rejects_path_traversal_identifiers() {
    let directory = tempfile::tempdir().expect("tempdir");
    let store = RunStore::new(directory.path());
    let mut run = run(
        "../escape",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    run.run_id = "../escape".to_owned();
    assert!(matches!(
        store.save_run(&run),
        Err(StorageError::InvalidIdentifier(_))
    ));
}

#[test]
fn detects_corrupted_documents() {
    let directory = tempfile::tempdir().expect("tempdir");
    let store = RunStore::new(directory.path());
    let path = directory.path().join("corrupt.json");
    std::fs::write(&path, "{not json").expect("write");
    assert!(matches!(
        store.load_run(&path),
        Err(StorageError::Corrupt { .. })
    ));
}

#[test]
fn baseline_references_an_exact_run() {
    let directory = tempfile::tempdir().expect("tempdir");
    let store = RunStore::new(directory.path());
    let stored = store
        .save_run(&run(
            "run-baseline",
            definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
        ))
        .expect("save");
    let baseline = store.set_baseline(&stored).expect("baseline");
    assert!(baseline.trusted);
    let loaded = store
        .load_baseline(
            &stored.run.environment.id,
            &stored.run.configuration.profile,
        )
        .expect("load baseline");
    let resolved = store.baseline_run(&loaded).expect("resolve");
    assert_eq!(resolved.run.run_id, "run-baseline");
}

#[test]
fn dirty_measurements_are_not_trusted_baselines() {
    let directory = tempfile::tempdir().expect("tempdir");
    let store = RunStore::new(directory.path());
    let mut definition = definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0));
    definition.checkpoints[0]
        .provenance
        .as_mut()
        .expect("provenance")
        .dirty_fingerprint = Some("dirty".to_owned());
    let stored = store.save_run(&run("run-dirty", definition)).expect("save");
    let baseline = store.set_baseline(&stored).expect("baseline");
    assert!(!baseline.trusted);
}

#[test]
fn unknown_revision_is_recorded_explicitly() {
    let directory = tempfile::tempdir().expect("tempdir");
    let store = RunStore::new(directory.path());
    let mut run = run(
        "run-unknown",
        definition(measurement("mathematics.vector", 1_000, 3, 2_000_000.0)),
    );
    run.orchestrator_revision.commit = "unknown".to_owned();
    run.orchestrator_revision.known = false;
    run.orchestrator_revision.object_format = None;
    store.save_run(&run).expect("unknown revision is storable");
}

#[test]
fn refuses_baseline_paths_with_parent_segments() {
    let directory = tempfile::tempdir().expect("tempdir");
    let store = RunStore::new(directory.path());
    let mut baseline = boundless_benchmark::storage::Baseline {
        schema_version: 1,
        environment_id: "test-environment".to_owned(),
        profile: "smoke".to_owned(),
        run_id: "run".to_owned(),
        commit: support::COMMIT.to_owned(),
        created_at: "now".to_owned(),
        run_path: "../outside.json".to_owned(),
        trusted: false,
    };
    assert!(matches!(
        store.baseline_run(&baseline),
        Err(StorageError::UnsafePath(_))
    ));
    baseline.run_path = "runs/test-environment/run.json".to_owned();
    assert!(matches!(
        store.baseline_run(&baseline),
        Err(StorageError::Unreadable { .. })
    ));
}
