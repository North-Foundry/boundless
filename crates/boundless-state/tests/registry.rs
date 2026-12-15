use boundless_state::{Error, Registry};

#[test]
/**
 * Verify typed values, nested reads, and nullable JSON state.
 */
fn typed_values_hierarchical_reads_and_null() {
    let registry = Registry::new();
    let boolean = registry.register("/a/enabled", true).unwrap();
    let number = registry.register("/a/count", 7_u64).unwrap();
    let text = registry.register("/a/name", String::from("axis")).unwrap();
    let nullable = registry.register("/a/optional", None::<String>).unwrap();
    assert_eq!(
        registry.read("/a/enabled").unwrap(),
        serde_json::Value::Bool(true)
    );
    assert_eq!(registry.read("/").unwrap()["a"]["count"], 7);
    assert_eq!(
        registry.read("/a/optional").unwrap(),
        serde_json::Value::Null
    );
    let root_snapshot = registry.observer().observe(&["/".into()]).unwrap();
    assert_eq!(root_snapshot.payload.len(), 1);
    assert_eq!(root_snapshot.payload["/"]["a"]["enabled"], true);
    let mut transaction = registry.transaction();
    transaction.set(&boolean, false).unwrap();
    transaction.set(&number, 9).unwrap();
    transaction.set(&text, String::from("X")).unwrap();
    transaction
        .set(&nullable, Some(String::from("present")))
        .unwrap();
    transaction.commit().unwrap();
    assert_eq!(
        registry.read("/a/count").unwrap(),
        serde_json::Value::from(9_u64)
    );
    assert_eq!(registry.read("/a/optional").unwrap(), "present");
}

#[test]
/**
 * Verify malformed paths, duplicates, and leaf/branch conflicts are rejected.
 */
fn paths_duplicates_and_leaf_branch_conflicts_are_rejected() {
    let registry = Registry::new();
    registry.register("/a", 1_u64).unwrap();
    assert!(matches!(
        registry.register("/a", 2_u64),
        Err(Error::DuplicatePath(_))
    ));
    assert!(matches!(
        registry.register("/a/b", 2_u64),
        Err(Error::PathConflict(_))
    ));
    for path in ["a", "/", "/a/", "/a//b", "/a.b", "/é"] {
        assert!(
            matches!(registry.register(path, 1_u64), Err(Error::InvalidPath(_))),
            "{path}"
        );
    }
    assert!(matches!(
        registry.read("/missing"),
        Err(Error::MissingPath(_))
    ));
}

#[test]
/**
 * Verify foreign handles cannot partially stage a registry transaction.
 */
fn transactions_reject_foreign_handles_before_mutation() {
    let registry = Registry::new();
    let first = registry.register("/first", 1_u64).unwrap();
    let other_registry = Registry::new();
    let foreign = other_registry.register("/foreign", false).unwrap();
    let mut transaction = registry.transaction();
    transaction.set(&first, 2).unwrap();
    assert!(matches!(
        transaction.set(&foreign, true),
        Err(Error::ForeignHandle)
    ));
    drop(transaction);
    assert_eq!(
        registry.read("/first").unwrap(),
        serde_json::Value::from(1_u64)
    );
}

#[test]
/**
 * Verify overlapping observation roots deduplicate and track dynamic changes.
 */
fn observation_deduplicates_roots_detects_changes_and_new_leaves() {
    let registry = Registry::new();
    let value = registry.register("/machine/axis/X", 1.5_f64).unwrap();
    let observer = registry.observer();
    let initial = observer
        .observe(&["/machine".into(), "/machine/axis".into()])
        .unwrap();
    assert_eq!(initial.payload.len(), 1);
    assert_eq!(initial.payload["/machine"]["axis"]["X"], 1.5);
    assert!(observer.poll().unwrap().payload.is_empty());
    let mut transaction = registry.transaction();
    transaction.set(&value, 2.5).unwrap();
    transaction.commit().unwrap();
    assert_eq!(observer.poll().unwrap().payload["/machine/axis/X"], 2.5);
    registry.register("/machine/axis/Y", 4.0_f64).unwrap();
    assert_eq!(observer.poll().unwrap().payload["/machine/axis/Y"], 4.0);
    observer.unobserve(&["/machine".into()]).unwrap();
    assert!(observer.poll().unwrap().payload.is_empty());
}

#[test]
/**
 * Verify subtree matching uses path boundaries and observers stay independent.
 */
fn subtree_matching_respects_segment_boundaries_and_observers_are_independent() {
    let registry = Registry::new();
    registry.register("/cnc/mode", "auto").unwrap();
    registry.register("/cnc_custom/mode", "manual").unwrap();
    let cnc = registry.observer();
    let unrelated = registry.observer();
    assert_eq!(cnc.observe(&["/cnc".into()]).unwrap().payload.len(), 1);
    assert!(unrelated.poll().unwrap().payload.is_empty());
}

#[test]
/**
 * Verify the root subscription deduplicates child roots and remains user-removable.
 */
fn root_observation_deduplicates_descendant_roots() {
    let registry = Registry::new();
    let value = registry.register("/a/value", 1_u64).unwrap();
    let observer = registry.observer();
    let batch = observer
        .observe(&["/missing".into(), "/a".into(), "/".into()])
        .unwrap();
    assert_eq!(batch.payload.len(), 1);
    assert_eq!(batch.payload["/"], serde_json::json!({"a": {"value": 1}}));
    assert!(batch.removed.is_empty());

    let reverse = registry.observer();
    let batch = reverse.observe(&["/a".into(), "/".into()]).unwrap();
    assert_eq!(batch.payload.len(), 1);
    assert_eq!(batch.payload["/"]["a"]["value"], 1);
    assert!(batch.removed.is_empty());

    observer.unobserve(&["/".into()]).unwrap();
    let mut transaction = registry.transaction();
    transaction.set(&value, 2).unwrap();
    transaction.commit().unwrap();
    assert_eq!(observer.poll().unwrap().payload["/a/value"], 2);
}

#[test]
/**
 * Verify non-finite scalar values fail at JSON serialization boundaries.
 */
fn non_finite_scalar_is_rejected_during_registration() {
    let registry = Registry::new();
    assert!(matches!(
        registry.register("/value", f64::NAN),
        Err(Error::Serialization(_))
    ));
    registry.register("/value", 1.0_f64).unwrap();
    assert!(matches!(
        registry.register("/optional", Some(f64::INFINITY)),
        Err(Error::Serialization(_))
    ));
}

#[test]
/**
 * Verify non-finite numbers are rejected recursively in optional and nested data.
 */
fn non_finite_optional_and_nested_numbers_are_rejected() {
    #[derive(serde::Serialize)]
    struct NestedState {
        reading: Option<f64>,
    }

    let registry = Registry::new();
    assert!(matches!(
        registry.register("/optional", Some(f64::NAN)),
        Err(Error::Serialization(_))
    ));
    assert!(matches!(
        registry.register(
            "/nested",
            NestedState {
                reading: Some(f64::NAN),
            }
        ),
        Err(Error::Serialization(_))
    ));
    registry
        .register("/nested", NestedState { reading: Some(1.0) })
        .unwrap();
}

#[test]
/**
 * Verify serialization failures are returned before a path enters the registry.
 */
fn unserializable_initial_value_does_not_register() {
    struct InvalidValue;

    impl serde::Serialize for InvalidValue {
        fn serialize<S>(&self, _: S) -> Result<S::Ok, S::Error>
        where
            S: serde::Serializer,
        {
            Err(serde::ser::Error::custom(
                "intentional serialization failure",
            ))
        }
    }

    let registry = Registry::new();
    assert!(matches!(
        registry.register("/value", InvalidValue),
        Err(Error::Serialization(_))
    ));
    registry.register("/value", "valid").unwrap();
}

#[test]
/**
 * Verify multi-path reads observe one atomic transaction generation.
 */
fn read_many_returns_a_consistent_snapshot() {
    let registry = Registry::new();
    let first = registry.register("/pair/first", 0_u64).unwrap();
    let second = registry.register("/pair/second", 0_u64).unwrap();
    let writer_registry = registry.clone();
    let writer = std::thread::spawn(move || {
        for value in 1..500 {
            let mut transaction = writer_registry.transaction();
            transaction.set(&first, value).unwrap();
            transaction.set(&second, value).unwrap();
            transaction.commit().unwrap();
        }
    });
    let paths = vec!["/pair/first".into(), "/pair/second".into()];
    for _ in 0..500 {
        let values = registry.read_many(&paths).unwrap();
        assert_eq!(values["/pair/first"], values["/pair/second"]);
    }
    writer.join().unwrap();
}

#[test]
/**
 * Verify serialized no-op updates are suppressed and removed leaves are listed.
 */
fn unchanged_serialized_values_do_not_publish_and_removal_is_explicit() {
    let registry = Registry::new();
    let handle = registry.register("/tree/leaf", 5_u64).unwrap();
    let observer = registry.observer();
    observer.observe(&["/tree".into()]).unwrap();
    let mut same_value = registry.transaction();
    same_value.set(&handle, 5).unwrap();
    same_value.commit().unwrap();
    assert!(observer.poll().unwrap().payload.is_empty());

    registry.remove("/tree/leaf").unwrap();
    let removed = observer.poll().unwrap();
    assert_eq!(removed.payload, Default::default());
    assert_eq!(removed.removed, vec!["/tree/leaf"]);
    assert!(matches!(registry.read("/tree"), Err(Error::MissingPath(_))));
    let replacement = registry.register("/tree/leaf", 8_u64).unwrap();
    let mut stale_update = registry.transaction();
    assert!(matches!(
        stale_update.set(&handle, 9),
        Err(Error::StaleHandle(_))
    ));
    let mut in_flight = registry.transaction();
    in_flight.set(&replacement, 9).unwrap();
    registry.remove("/tree/leaf").unwrap();
    let newer = registry.register("/tree/leaf", 11_u64).unwrap();
    assert!(matches!(in_flight.commit(), Err(Error::StaleHandle(_))));
    let mut fresh_update = registry.transaction();
    fresh_update.set(&newer, 10).unwrap();
    fresh_update.commit().unwrap();
    assert_eq!(registry.read("/tree/leaf").unwrap(), 10);
}

#[test]
/**
 * Verify unobserving a root retains pending changes for other active roots.
 */
fn unobserve_preserves_pending_changes_for_remaining_roots() {
    let registry = Registry::new();
    let active = registry.register("/active/value", 1_u64).unwrap();
    registry.register("/other/value", 3_u64).unwrap();
    let observer = registry.observer();
    observer
        .observe(&["/active".into(), "/other".into()])
        .unwrap();
    let mut update = registry.transaction();
    update.set(&active, 2).unwrap();
    update.commit().unwrap();
    observer.unobserve(&["/other".into()]).unwrap();
    assert_eq!(observer.poll().unwrap().payload["/active/value"], 2);
}

#[test]
/**
 * Verify a failed snapshot leaves subscriptions and cursors unchanged.
 */
fn failed_observation_preserves_the_previous_subscription_set() {
    let registry = Registry::new();
    let value = registry.register("/a/value", 1_u64).unwrap();
    let observer = registry.observer();
    observer.observe(&["/a".into()]).unwrap();
    assert!(matches!(
        observer.observe(&["/new".into(), "/bad path".into()]),
        Err(Error::InvalidPath(_))
    ));

    let mut transaction = registry.transaction();
    transaction.set(&value, 2).unwrap();
    transaction.commit().unwrap();
    registry.register("/new/value", 3_u64).unwrap();
    let batch = observer.poll().unwrap();
    assert_eq!(batch.payload.len(), 1);
    assert_eq!(batch.payload["/a/value"], 2);
    assert!(!batch.payload.contains_key("/new/value"));
}

#[test]
/**
 * Verify registry reads remain valid while a concurrent writer commits updates.
 */
fn concurrent_readers_observe_valid_values() {
    let registry = Registry::new();
    let handle = registry.register("/counter", 0_u64).unwrap();
    let writer_registry = registry.clone();
    let writer_handle = handle.clone();
    let writer = std::thread::spawn(move || {
        for value in 1..100 {
            let mut transaction = writer_registry.transaction();
            transaction.set(&writer_handle, value).unwrap();
            transaction.commit().unwrap();
        }
    });
    for _ in 0..100 {
        assert!(registry.read("/counter").unwrap().as_u64().is_some());
    }
    writer.join().unwrap();
}

/**
 * A slow observer sees at most the latest version of any live leaf. A
 * structural transition cannot turn a removed leaf into a JSON null.
 */
#[test]
fn slow_observer_and_branch_replacement() {
    let registry = Registry::new();
    let observer = registry.observer();
    assert_eq!(registry.read("/").unwrap(), serde_json::json!({}));
    assert_eq!(
        observer.observe(&["/dynamic".into()]).unwrap().removed,
        ["/dynamic"]
    );
    let handle = registry.register("/dynamic", 0_u64).unwrap();
    for index in 1..=10000 {
        let mut tx = registry.transaction();
        tx.set(&handle, index).unwrap();
        tx.commit().unwrap();
    }
    let latest = observer.poll().unwrap();
    assert_eq!(latest.payload.len(), 1);
    assert_eq!(latest.payload["/dynamic"], 10000);
    registry.remove("/dynamic").unwrap();
    registry.register("/dynamic/new", None::<u64>).unwrap();
    let replacement = observer.poll().unwrap();
    assert_eq!(replacement.removed, ["/dynamic"]);
    assert!(replacement.payload["/dynamic/new"].is_null());
}
