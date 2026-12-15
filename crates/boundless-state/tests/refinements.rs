use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Barrier};
use std::thread;

use boundless_state::{Error, Registry};
use serde::Serialize;
use serde_json::json;

#[derive(Clone, Debug, PartialEq, Serialize)]
struct Reading {
    position: f64,
    label: String,
    flags: Vec<u8>,
}

#[test]
fn typed_reads_clone_values_and_reject_foreign_or_stale_handles() {
    let state = Registry::new();
    let initial = Reading {
        position: 1.5,
        label: "initial".into(),
        flags: vec![1, 2],
    };
    let updated = Reading {
        position: 2.5,
        label: "updated".into(),
        flags: vec![3],
    };
    let handle = state.register("/reading", initial.clone()).unwrap();
    assert_eq!(handle.path(), "/reading");
    assert_eq!(handle.read(&state).unwrap(), initial);

    let other = Registry::new();
    assert!(matches!(handle.read(&other), Err(Error::ForeignHandle)));

    let mut transaction = state.transaction();
    transaction.set(&handle, updated.clone()).unwrap();
    transaction.commit().unwrap();
    let mut snapshot = handle.read(&state).unwrap();
    assert_eq!(snapshot, updated);
    snapshot.position = 99.0;
    assert_eq!(handle.read(&state).unwrap(), updated);

    state.remove("/reading").unwrap();
    assert!(matches!(handle.read(&state), Err(Error::StaleHandle(_))));
    let replacement = state.register("/reading", 7_u64).unwrap();
    assert_eq!(replacement.read(&state).unwrap(), 7);
    assert!(matches!(handle.read(&state), Err(Error::StaleHandle(_))));
    let mut stale = state.transaction();
    assert!(matches!(
        stale.set(&handle, initial),
        Err(Error::StaleHandle(_))
    ));
}

#[derive(Clone)]
struct CountingValue {
    value: u64,
    calls: Arc<AtomicUsize>,
}

impl Serialize for CountingValue {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        self.calls.fetch_add(1, Ordering::SeqCst);
        serializer.serialize_u64(self.value)
    }
}

#[test]
fn values_are_serialized_once_and_reads_reuse_cached_json() {
    let state = Registry::new();
    let initial_calls = Arc::new(AtomicUsize::new(0));
    let handle = state
        .register(
            "/counted",
            CountingValue {
                value: 5,
                calls: Arc::clone(&initial_calls),
            },
        )
        .unwrap();
    assert_eq!(initial_calls.load(Ordering::SeqCst), 1);

    let observer = state.observer();
    observer.observe(&["/counted".into()]).unwrap();
    for _ in 0..16 {
        assert_eq!(state.read("/counted").unwrap(), json!(5));
        assert_eq!(handle.read(&state).unwrap().value, 5);
    }
    assert_eq!(
        state.read_many(&["/counted".into()]).unwrap()["/counted"],
        5
    );
    assert_eq!(initial_calls.load(Ordering::SeqCst), 1);

    let next_calls = Arc::new(AtomicUsize::new(0));
    let mut transaction = state.transaction();
    transaction
        .set(
            &handle,
            CountingValue {
                value: 6,
                calls: Arc::clone(&next_calls),
            },
        )
        .unwrap();
    assert_eq!(next_calls.load(Ordering::SeqCst), 1);
    transaction.commit().unwrap();
    assert_eq!(initial_calls.load(Ordering::SeqCst), 1);
    assert_eq!(next_calls.load(Ordering::SeqCst), 1);

    assert_eq!(state.read("/counted").unwrap(), json!(6));
    assert_eq!(handle.read(&state).unwrap().value, 6);
    assert_eq!(observer.poll().unwrap().payload["/counted"], 6);
    assert_eq!(initial_calls.load(Ordering::SeqCst), 1);
    assert_eq!(next_calls.load(Ordering::SeqCst), 1);
}

struct OneShotFinite {
    calls: Arc<AtomicUsize>,
}

impl Serialize for OneShotFinite {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        if self.calls.fetch_add(1, Ordering::SeqCst) == 0 {
            serializer.serialize_f64(1.5)
        } else {
            serializer.serialize_f64(f64::NAN)
        }
    }
}

#[derive(Serialize)]
enum Shape {
    Unit,
    Newtype(u8),
    Tuple(i64, String),
    Struct { x: f64, ok: bool },
}

#[derive(Serialize)]
struct UnitStruct;

#[derive(Serialize)]
struct RichValue {
    none: Option<u32>,
    some: Option<u32>,
    numbers: Vec<i16>,
    number_map: BTreeMap<u32, String>,
    bool_map: BTreeMap<bool, u8>,
    char_map: BTreeMap<char, u8>,
    unit: (),
    unit_struct: UnitStruct,
    unit_variant: Shape,
    newtype_variant: Shape,
    tuple_variant: Shape,
    struct_variant: Shape,
}

#[test]
fn single_pass_serializer_rejects_non_finite_without_second_traversal_and_matches_json() {
    let calls = Arc::new(AtomicUsize::new(0));
    let state = Registry::new();
    state
        .register(
            "/one-shot",
            OneShotFinite {
                calls: Arc::clone(&calls),
            },
        )
        .unwrap();
    assert_eq!(calls.load(Ordering::SeqCst), 1);
    assert_eq!(state.read("/one-shot").unwrap(), json!(1.5));
    assert_eq!(calls.load(Ordering::SeqCst), 1);

    let rich = RichValue {
        none: None,
        some: Some(9),
        numbers: vec![-3, 0, 7],
        number_map: BTreeMap::from([(1, "one".to_owned()), (2, "two".to_owned())]),
        bool_map: BTreeMap::from([(false, 0), (true, 1)]),
        char_map: BTreeMap::from([('a', 1), ('b', 2)]),
        unit: (),
        unit_struct: UnitStruct,
        unit_variant: Shape::Unit,
        newtype_variant: Shape::Newtype(3),
        tuple_variant: Shape::Tuple(-4, "tuple".into()),
        struct_variant: Shape::Struct { x: 2.25, ok: true },
    };
    let expected = serde_json::to_value(&rich).unwrap();
    state.register("/rich", rich).unwrap();
    assert_eq!(state.read("/rich").unwrap(), expected);
}

#[test]
fn subtree_queries_and_removal_respect_segment_boundaries() {
    let state = Registry::new();
    for (path, value) in [
        ("/a/x", 1_u64),
        ("/a/b/z", 2),
        ("/a-else/y", 3),
        ("/a0/y", 4),
        ("/ab/y", 5),
    ] {
        state.register(path, value).unwrap();
    }

    assert_eq!(state.read("/a").unwrap(), json!({"b": {"z": 2}, "x": 1}));
    assert_eq!(state.read("/a-else").unwrap(), json!({"y": 3}));
    assert_eq!(
        state
            .read_many(&["/a/b".into(), "/a".into(), "/a/b".into()])
            .unwrap(),
        BTreeMap::from([
            ("/a".into(), json!({"b": {"z": 2}, "x": 1})),
            ("/a/b".into(), json!({"z": 2})),
        ])
    );

    state.remove("/a").unwrap();
    assert!(matches!(state.read("/a"), Err(Error::MissingPath(_))));
    assert_eq!(state.read("/a-else/y").unwrap(), 3);
    assert_eq!(state.read("/a0/y").unwrap(), 4);
    assert_eq!(state.read("/ab/y").unwrap(), 5);
    assert!(matches!(state.remove("/a"), Err(Error::MissingPath(_))));
}

#[derive(Clone)]
struct UpdateValue {
    value: u64,
    fail: bool,
}

impl Serialize for UpdateValue {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        if self.fail {
            Err(serde::ser::Error::custom("intentional update failure"))
        } else {
            serializer.serialize_u64(self.value)
        }
    }
}

#[test]
fn transaction_duplicate_detection_scales_and_failures_remain_atomic() {
    let state = Registry::new();
    let handles: Vec<_> = (0..24)
        .map(|index| {
            state
                .register(&format!("/many/leaf{index}"), 0_u64)
                .unwrap()
        })
        .collect();
    let mut transaction = state.transaction();
    transaction.set(&handles[0], 1).unwrap();
    assert!(matches!(
        transaction.set(&handles[0], 2),
        Err(Error::DuplicatePath(_))
    ));
    for (index, handle) in handles.iter().enumerate().skip(1) {
        transaction.set(handle, index as u64).unwrap();
    }
    assert!(matches!(
        transaction.set(&handles[23], 99),
        Err(Error::DuplicatePath(_))
    ));
    transaction.commit().unwrap();
    assert_eq!(state.read("/many/leaf23").unwrap(), 23);

    let plain = state
        .register(
            "/typed",
            UpdateValue {
                value: 5,
                fail: false,
            },
        )
        .unwrap();
    let mut failed = state.transaction();
    assert!(matches!(
        failed.set(
            &plain,
            UpdateValue {
                value: 9,
                fail: true,
            }
        ),
        Err(Error::Serialization(_))
    ));
    failed
        .set(
            &plain,
            UpdateValue {
                value: 9,
                fail: false,
            },
        )
        .unwrap();
    failed.commit().unwrap();
    assert_eq!(state.read("/typed").unwrap(), 9);

    let float = state.register("/float", 1.0_f64).unwrap();
    let mut non_finite = state.transaction();
    assert!(matches!(
        non_finite.set(&float, f64::NAN),
        Err(Error::Serialization(_))
    ));
    non_finite.set(&float, 2.5).unwrap();
    non_finite.commit().unwrap();
    assert_eq!(state.read("/float").unwrap(), 2.5);

    let first = state.register("/atomic/first", 1_u64).unwrap();
    let second = state.register("/atomic/second", 2_u64).unwrap();
    let mut stale = state.transaction();
    stale.set(&first, 10).unwrap();
    stale.set(&second, 20).unwrap();
    state.remove("/atomic/second").unwrap();
    state.register("/atomic/second", 30_u64).unwrap();
    assert!(matches!(stale.commit(), Err(Error::StaleHandle(_))));
    assert_eq!(state.read("/atomic/first").unwrap(), 1);
    assert_eq!(state.read("/atomic/second").unwrap(), 30);
}

struct BlockingValue {
    gates: Option<(Arc<Barrier>, Arc<Barrier>)>,
    value: u64,
}

impl Serialize for BlockingValue {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        if let Some((entered, release)) = &self.gates {
            entered.wait();
            release.wait();
        }
        serializer.serialize_u64(self.value)
    }
}

#[test]
fn serialization_never_holds_registry_locks() {
    let state = Registry::new();
    let handle = state
        .register(
            "/blocked",
            BlockingValue {
                gates: None,
                value: 1,
            },
        )
        .unwrap();
    let entered = Arc::new(Barrier::new(2));
    let release = Arc::new(Barrier::new(2));
    let thread_handle = handle.clone();
    let thread_entered = Arc::clone(&entered);
    let thread_release = Arc::clone(&release);
    let transaction = state.transaction();
    let worker = thread::spawn(move || {
        let mut transaction = transaction;
        let result = transaction.set(
            &thread_handle,
            BlockingValue {
                gates: Some((thread_entered, thread_release)),
                value: 99,
            },
        );
        (transaction, result)
    });

    entered.wait();
    state.remove("/blocked").unwrap();
    state
        .register(
            "/blocked",
            BlockingValue {
                gates: None,
                value: 7,
            },
        )
        .unwrap();
    release.wait();
    let (transaction, set_result) = worker.join().unwrap();
    assert!(set_result.is_ok());
    assert!(matches!(transaction.commit(), Err(Error::StaleHandle(_))));
    assert_eq!(state.read("/blocked").unwrap(), 7);
}

#[derive(Clone, Serialize)]
struct Projected {
    visible: u64,
    #[serde(skip)]
    hidden: u64,
}

#[test]
fn json_equivalent_update_replaces_typed_value_without_observer_delta() {
    let state = Registry::new();
    let handle = state
        .register(
            "/projected",
            Projected {
                visible: 1,
                hidden: 1,
            },
        )
        .unwrap();
    let observer = state.observer();
    observer.observe(&["/projected".into()]).unwrap();

    let mut transaction = state.transaction();
    transaction
        .set(
            &handle,
            Projected {
                visible: 1,
                hidden: 2,
            },
        )
        .unwrap();
    transaction.commit().unwrap();

    assert_eq!(handle.read(&state).unwrap().hidden, 2);
    assert_eq!(state.read("/projected").unwrap(), json!({"visible": 1}));
    assert!(observer.poll().unwrap().payload.is_empty());
}

#[test]
fn overlapping_subscriptions_unobserve_exact_roots_and_preserve_pending_deltas() {
    let state = Registry::new();
    let child_a = state.register("/branch/child/a", 1_u64).unwrap();
    let child_b = state.register("/branch/child/b", 2_u64).unwrap();
    let other = state.register("/branch/other", 3_u64).unwrap();

    let observer = state.observer();
    let initial = observer
        .observe(&["/branch".into(), "/branch/child".into()])
        .unwrap();
    assert_eq!(initial.payload.len(), 1);
    assert_eq!(
        initial.payload["/branch"],
        json!({"child": {"a": 1, "b": 2}, "other": 3})
    );

    let mut transaction = state.transaction();
    transaction.set(&child_a, 10).unwrap();
    transaction.set(&other, 30).unwrap();
    transaction.commit().unwrap();
    observer.unobserve(&["/branch".into()]).unwrap();
    let batch = observer.poll().unwrap();
    assert_eq!(
        batch.payload,
        BTreeMap::from([("/branch/child/a".into(), json!(10))])
    );
    assert!(batch.removed.is_empty());

    let reverse = state.observer();
    reverse.observe(&["/branch/child".into()]).unwrap();
    reverse.observe(&["/branch".into()]).unwrap();
    let mut transaction = state.transaction();
    transaction.set(&child_a, 11).unwrap();
    transaction.set(&child_b, 20).unwrap();
    transaction.set(&other, 40).unwrap();
    transaction.commit().unwrap();
    reverse.unobserve(&["/branch".into()]).unwrap();
    let batch = reverse.poll().unwrap();
    assert_eq!(
        batch.payload,
        BTreeMap::from([
            ("/branch/child/a".into(), json!(11)),
            ("/branch/child/b".into(), json!(20)),
        ])
    );
    assert!(batch.removed.is_empty());
}

#[test]
fn observer_reports_branch_to_leaf_replacement_and_nullable_replacement() {
    let state = Registry::new();
    state.register("/tree/a/x", 1_u64).unwrap();
    state.register("/tree/b/y", 2_u64).unwrap();
    let observer = state.observer();
    observer.observe(&["/tree".into()]).unwrap();

    state.remove("/tree").unwrap();
    state.register("/tree", 7_u64).unwrap();
    let batch = observer.poll().unwrap();
    assert_eq!(batch.payload, BTreeMap::from([("/tree".into(), json!(7))]));
    assert_eq!(batch.removed, ["/tree/a/x", "/tree/b/y"]);
    assert_eq!(observer.poll().unwrap(), Default::default());

    let snapshot = observer.observe(&["/tree".into()]).unwrap();
    assert_eq!(snapshot.removed, Vec::<String>::new());
    assert_eq!(snapshot.payload["/tree"], 7);

    let leaf_to_branch = Registry::new();
    leaf_to_branch.register("/node", None::<u64>).unwrap();
    let observer = leaf_to_branch.observer();
    observer.observe(&["/node".into()]).unwrap();
    leaf_to_branch.remove("/node").unwrap();
    leaf_to_branch.register("/node/child", None::<u64>).unwrap();
    let batch = observer.poll().unwrap();
    assert_eq!(
        batch.payload,
        BTreeMap::from([("/node/child".into(), serde_json::Value::Null)])
    );
    assert_eq!(batch.removed, ["/node"]);
    assert_eq!(observer.poll().unwrap(), Default::default());
}

#[test]
fn descendant_observer_tracks_replacement_above_its_root() {
    let state = Registry::new();
    let observer = state.observer();
    let initial = observer.observe(&["/node/child".into()]).unwrap();
    assert_eq!(initial.removed, ["/node/child"]);

    state.register("/node", 1_u64).unwrap();
    let batch = observer.poll().unwrap();
    assert!(batch.payload.is_empty() && batch.removed.is_empty());

    state.remove("/node").unwrap();
    state.register("/node/child", 2_u64).unwrap();
    let batch = observer.poll().unwrap();
    assert_eq!(
        batch.payload,
        BTreeMap::from([("/node/child".into(), json!(2))])
    );
    assert!(batch.removed.is_empty());
}

#[test]
fn concurrent_transactions_and_reads_remain_atomic() {
    let state = Registry::new();
    let left = state.register("/pair/left", 0_u64).unwrap();
    let right = state.register("/pair/right", 0_u64).unwrap();
    let observer = state.observer();
    observer.observe(&["/pair".into()]).unwrap();
    let writers = 4;
    let barrier = Arc::new(Barrier::new(writers + 1));
    let mut threads = Vec::new();
    for writer in 0..writers {
        let state = state.clone();
        let left = left.clone();
        let right = right.clone();
        let barrier = Arc::clone(&barrier);
        threads.push(thread::spawn(move || {
            barrier.wait();
            for iteration in 0..150_u64 {
                let value = writer as u64 * 1_000_000 + iteration;
                let mut transaction = state.transaction();
                transaction.set(&left, value).unwrap();
                transaction.set(&right, value).unwrap();
                transaction.commit().unwrap();
            }
        }));
    }
    barrier.wait();
    let paths = vec!["/pair/left".into(), "/pair/right".into()];
    for _ in 0..2_000 {
        let snapshot = state.read_many(&paths).unwrap();
        assert_eq!(snapshot["/pair/left"], snapshot["/pair/right"]);
    }
    while !threads.iter().all(|thread| thread.is_finished()) {
        let batch = observer.poll().unwrap();
        if !batch.payload.is_empty() {
            assert!(batch.payload.contains_key("/pair/left"));
            assert!(batch.payload.contains_key("/pair/right"));
            assert_eq!(batch.payload["/pair/left"], batch.payload["/pair/right"]);
        }
    }
    for thread in threads {
        thread.join().unwrap();
    }
    let final_batch = observer.poll().unwrap();
    if !final_batch.payload.is_empty() {
        assert_eq!(
            final_batch.payload["/pair/left"],
            final_batch.payload["/pair/right"]
        );
    }
    let final_values = state.read_many(&paths).unwrap();
    assert_eq!(final_values["/pair/left"], final_values["/pair/right"]);
}

#[test]
fn commit_makes_progress_under_continuous_writer_contention() {
    let state = Registry::new();
    let left = state.register("/hot/left", 0_u64).unwrap();
    let right = state.register("/hot/right", 0_u64).unwrap();
    let observer = state.observer();
    observer.observe(&["/hot".into()]).unwrap();

    let stop = Arc::new(AtomicBool::new(false));
    let barrier = Arc::new(Barrier::new(3));
    let mut writers = Vec::new();
    for writer in 0..2_u64 {
        let state = state.clone();
        let left = left.clone();
        let right = right.clone();
        let stop = Arc::clone(&stop);
        let barrier = Arc::clone(&barrier);
        writers.push(thread::spawn(move || {
            barrier.wait();
            let mut sequence = writer * 1_000_000;
            while !stop.load(Ordering::Relaxed) {
                sequence += 1;
                let mut transaction = state.transaction();
                transaction.set(&left, sequence).unwrap();
                transaction.set(&right, sequence).unwrap();
                transaction.commit().unwrap();
            }
        }));
    }

    barrier.wait();
    let paths = vec!["/hot/left".into(), "/hot/right".into()];
    for value in 1..=100_u64 {
        let value = 10_000_000 + value;
        let mut transaction = state.transaction();
        transaction.set(&left, value).unwrap();
        transaction.set(&right, value).unwrap();
        transaction.commit().unwrap();

        let snapshot = state.read_many(&paths).unwrap();
        assert_eq!(snapshot["/hot/left"], snapshot["/hot/right"]);
        let batch = observer.poll().unwrap();
        if !batch.payload.is_empty() {
            assert_eq!(batch.payload["/hot/left"], batch.payload["/hot/right"]);
        }
    }
    stop.store(true, Ordering::Relaxed);
    for writer in writers {
        writer.join().unwrap();
    }

    let final_values = state.read_many(&paths).unwrap();
    assert_eq!(final_values["/hot/left"], final_values["/hot/right"]);
    let typed = left.read(&state).unwrap();
    assert_eq!(final_values["/hot/left"], json!(typed));
}
