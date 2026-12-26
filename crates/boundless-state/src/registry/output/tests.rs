//! Deterministic interleavings of close and mapped publication under the store lock.

use super::*;
use std::cell::RefCell;
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::time::Duration;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Point {
    BeforePublish,
    AfterPublish,
}

struct Hook {
    point: Point,
    callback: Box<dyn FnOnce()>,
}

thread_local! {
    static HOOK: RefCell<Option<Hook>> = const { RefCell::new(None) };
}

/** Invoke the one-shot test hook on the committing thread at the selected point. */
pub(super) fn run_hook(point: Point) {
    let hook = HOOK.with(|slot| {
        let mut slot = slot.borrow_mut();
        if slot.as_ref().is_some_and(|hook| hook.point == point) {
            slot.take()
        } else {
            None
        }
    });
    if let Some(hook) = hook {
        (hook.callback)();
    }
}

/** Stop one commit at a specified point and notify the consumer thread. */
fn pause_at(point: Point, entered: SyncSender<()>, resume: Receiver<()>) {
    HOOK.with(|slot| {
        *slot.borrow_mut() = Some(Hook {
            point,
            callback: Box::new(move || {
                entered.send(()).unwrap();
                resume.recv_timeout(Duration::from_secs(5)).unwrap();
            }),
        });
    });
}

/** Prepare two mapped states (one with fan-out) and an ordinary state. */
fn fixture() -> (Registry, Bindings, OutputReader, OutputReceipt) {
    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    for path in ["/first", "/second", "/ordinary"] {
        component.declare(
            StateDefinition::new(path, 0_i64)
                .lifetime(StateLifetime::Runtime)
                .external_access(Access::ReadOnly)
                .allow_read(&authority)
                .allow_write(&authority),
        );
        component.require_read_write::<i64>(path);
    }
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap().clone();
    let (reader, receipt) = bindings
        .output_handoff(&["/first", "/second", "/first"])
        .unwrap();
    (registry, bindings, reader, receipt)
}

/** Stage a mixed transaction affecting both mapped and ordinary states. */
fn batch(bindings: &Bindings, value: i64) -> AuthorizedTransaction {
    let mut batch = bindings.transaction();
    for path in ["/first", "/second", "/ordinary"] {
        batch
            .set(&bindings.write::<i64>(path).unwrap(), value)
            .unwrap();
    }
    batch
}

/** Close after slot staging and before the release CAS, rejecting every leaf. */
#[test]
fn close_wins_against_staged_but_unpublished_transaction() {
    let (registry, bindings, mut reader, receipt) = fixture();
    let first = batch(&bindings, 1).commit_versioned().unwrap();
    reader.confirm(reader.cutoff());
    let observer = registry.observer();
    observer.observe(&["/".into()]).unwrap();
    let transaction = batch(&bindings, 2);
    let (entered, wait) = sync_channel(0);
    let (resume, paused) = sync_channel(0);
    std::thread::scope(|scope| {
        let writer = scope.spawn(|| {
            pause_at(Point::BeforePublish, entered, paused);
            transaction.commit_versioned()
        });
        wait.recv_timeout(Duration::from_secs(5)).unwrap();
        // Both candidate slots were staged, but their version is beyond the
        // still-visible cutoff. Closure must prevent their CAS from succeeding.
        assert_eq!(reader.cutoff(), first);
        assert_eq!(reader.pending(0, first), None);
        assert_eq!(reader.pending(1, first), None);
        reader.close();
        reader.close();
        assert!(receipt.closed());
        assert_eq!(reader.cutoff(), first);
        reader.confirm(first + 1);
        assert_eq!(reader.pending(2, first + 1), None);
        resume.send(()).unwrap();
        assert!(matches!(writer.join().unwrap(), Err(Error::OutputClosed)));
    });
    assert!(observer.poll().unwrap().payload.is_empty());
    let snapshot = bindings.snapshot().unwrap();
    for path in ["/first", "/second", "/ordinary"] {
        assert_eq!(
            snapshot
                .read_versioned(&bindings.read::<i64>(path).unwrap())
                .unwrap(),
            (1, first)
        );
    }
    for index in 0..3 {
        assert!(receipt.transmitted(index, first));
        assert!(!receipt.transmitted(index, first + 1));
    }
    assert!(matches!(
        bindings.write::<i64>("/second").unwrap().write(3),
        Err(Error::OutputClosed)
    ));
    receipt
        .write_closed(&bindings.write::<i64>("/first").unwrap(), 3)
        .unwrap();
    assert_eq!(
        bindings
            .snapshot()
            .unwrap()
            .read_versioned(&bindings.read::<i64>("/first").unwrap())
            .unwrap(),
        (3, first + 1)
    );
    assert!(!receipt.transmitted(0, first + 1));
}

/** Close after release CAS but before registry mutation, preserving accepted delivery. */
#[test]
fn publication_wins_before_close_and_registry_commit_is_atomic() {
    let (registry, bindings, mut reader, receipt) = fixture();
    let observer = registry.observer();
    observer.observe(&["/".into()]).unwrap();
    let transaction = batch(&bindings, 5);
    let (entered, wait) = sync_channel(0);
    let (resume, paused) = sync_channel(0);
    std::thread::scope(|scope| {
        let writer = scope.spawn(|| {
            pause_at(Point::AfterPublish, entered, paused);
            transaction.commit_versioned()
        });
        wait.recv_timeout(Duration::from_secs(5)).unwrap();
        let cutoff = reader.cutoff();
        assert_eq!(cutoff, 1);
        for index in 0..3 {
            assert_eq!(reader.pending(index, cutoff), Some((5, cutoff)));
            assert!(!receipt.transmitted(index, cutoff));
        }
        reader.confirm(cutoff);
        reader.close();
        assert!(receipt.closed());
        for index in 0..3 {
            assert!(receipt.transmitted(index, cutoff));
            assert_eq!(reader.pending(index, cutoff), None);
        }
        resume.send(()).unwrap();
        assert_eq!(writer.join().unwrap().unwrap(), cutoff);
    });
    let changes = observer.poll().unwrap();
    assert_eq!(changes.payload.len(), 3);
    for path in ["/first", "/second", "/ordinary"] {
        assert_eq!(changes.payload[path], 5);
        assert_eq!(registry.read(path).unwrap(), 5);
    }
}
