use boundless_state::{
    Access, Bindings, Component, Error, LinkedState, Phase, Registry, StateDefinition,
    StateLifetime, StateSchema, WritePolicy,
};
use std::sync::{Barrier, atomic::AtomicBool};

/** Prepare mapped scalar leaves and one independent ordinary state. */
fn fixture() -> (Registry, LinkedState, Bindings) {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/outputs/digital", false)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&owner)
            .allow_write(&owner),
    );
    component.declare(
        StateDefinition::new("/outputs/integer", -1_i64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .range(-1, 100_000)
            .allow_read(&owner)
            .allow_write(&owner),
    );
    component.declare(
        StateDefinition::new("/outputs/numeric", -0.0_f64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&owner)
            .allow_write(&owner),
    );
    component.declare(
        StateDefinition::new("/outputs/local", 0_i64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&owner)
            .allow_write(&owner),
    );
    component.require_read_write::<bool>("/outputs/digital");
    component.require_read_write::<i64>("/outputs/integer");
    component.require_read_write::<f64>("/outputs/numeric");
    component.require_read_write::<i64>("/outputs/local");
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap().clone();
    (registry, linked, bindings)
}

/** Test cutoff, fan-out, atomic saturation, independent commits and equal writes. */
#[test]
fn cutoff_and_confirmation_preserve_atomic_batches_and_fanout() {
    let (_, linked, bindings) = fixture();
    let digital = bindings.read_write::<bool>("/outputs/digital").unwrap();
    let integer = bindings.read_write::<i64>("/outputs/integer").unwrap();
    let numeric = bindings.read_write::<f64>("/outputs/numeric").unwrap();
    let local = bindings.read_write::<i64>("/outputs/local").unwrap();
    digital.write(true).unwrap();
    let (mut reader, receipt) = bindings
        .output_handoff(&[
            "/outputs/digital",
            "/outputs/integer",
            "/outputs/digital",
            "/outputs/numeric",
        ])
        .unwrap();
    assert_eq!(reader.initial(0), (1, 1));
    assert_eq!(reader.initial(2), (1, 1));
    assert_eq!(reader.initial(1), (u64::MAX, 0));
    assert_eq!(reader.initial(3), ((-0.0_f64).to_bits(), 0));
    assert!(!receipt.transmitted(0, 1));
    let initial = reader.cutoff();
    let mut first = bindings.transaction();
    first.set(digital.writer(), true).unwrap();
    first.set(integer.writer(), 10).unwrap();
    let first = first.commit_versioned().unwrap();
    assert!(matches!(digital.write(false), Err(Error::OutputBusy)));
    let mut rejected = bindings.transaction();
    rejected.set(integer.writer(), 20).unwrap();
    rejected.set(local.writer(), 30).unwrap();
    assert!(matches!(rejected.commit(), Err(Error::OutputBusy)));
    assert_eq!(integer.read().unwrap(), 10);
    assert_eq!(local.read().unwrap(), 0);
    assert!(matches!(
        linked.reset(StateLifetime::Runtime),
        Err(Error::OutputBusy)
    ));
    assert!(reader.pending(0, initial).is_none());
    assert!(reader.pending(1, initial).is_none());
    let first_cutoff = reader.cutoff();
    assert_eq!(first_cutoff, first);
    numeric.write(0.5).unwrap();
    local.write(30).unwrap();
    assert_eq!(reader.pending(0, first_cutoff), Some((1, first)));
    assert_eq!(reader.pending(1, first_cutoff), Some((10, first)));
    assert_eq!(reader.pending(2, first_cutoff), Some((1, first)));
    assert_eq!(reader.pending(3, first_cutoff), None);
    assert!(!receipt.transmitted(0, first));
    assert!(!receipt.transmitted(1, first));
    // Failed exchanges leave the same pending frame for a later retry.
    assert_eq!(reader.pending(2, first_cutoff), Some((1, first)));
    reader.confirm(first_cutoff);
    for index in 0..3 {
        assert!(receipt.transmitted(index, first));
        assert_eq!(reader.pending(index, first_cutoff), None);
    }
    let mut repeat = bindings.transaction();
    repeat.set(digital.writer(), true).unwrap();
    let repeat = repeat.commit_versioned().unwrap();
    assert!(repeat > first);
    assert_eq!(reader.pending(0, first_cutoff), None);
    assert!(!receipt.transmitted(0, repeat));
    let cutoff = reader.cutoff();
    assert_eq!(reader.pending(0, cutoff), Some((1, repeat)));
    assert_eq!(reader.pending(2, cutoff), Some((1, repeat)));
    let (bits, version) = reader.pending(3, cutoff).unwrap();
    assert_eq!(bits, 0.5_f64.to_bits());
    assert!(!receipt.transmitted(3, version));
    reader.confirm(cutoff);
    assert!(receipt.transmitted(0, first));
    assert!(receipt.transmitted(0, repeat));
    assert!(receipt.transmitted(3, version));
    reader.confirm(first_cutoff);
    assert!(receipt.transmitted(0, repeat));
    linked.reset(StateLifetime::Runtime).unwrap();
    let reset = reader.cutoff();
    assert_eq!(reader.pending(0, reset), Some((0, reset)));
    assert_eq!(reader.pending(1, reset), Some((u64::MAX, reset)));
    assert_eq!(
        reader.pending(3, reset),
        Some(((-0.0_f64).to_bits(), reset))
    );
    assert_eq!(local.read().unwrap(), 0);
}

/** Test cancelled admission, failed delivery, closed local publication and rebinding. */
#[test]
fn closed_reader_cancels_pending_and_preserves_historical_receipts() {
    let (registry, _, bindings) = fixture();
    let integer = bindings.read_write::<i64>("/outputs/integer").unwrap();
    let local = bindings.read_write::<i64>("/outputs/local").unwrap();
    let (mut reader, receipt) = bindings.output_handoff(&["/outputs/integer"]).unwrap();
    assert!(matches!(
        receipt.write_closed(integer.writer(), 1),
        Err(Error::OutputBusy)
    ));
    assert!(matches!(
        registry.remove("/outputs"),
        Err(Error::OutputBusy)
    ));
    assert_eq!(local.read().unwrap(), 0);
    let mut first = bindings.transaction();
    first.set(integer.writer(), 1).unwrap();
    let first = first.commit_versioned().unwrap();
    let cutoff = reader.cutoff();
    assert_eq!(reader.pending(0, cutoff), Some((1, first)));
    reader.confirm(cutoff);
    let cancelled = AtomicBool::new(true);
    let mut transaction = bindings.transaction();
    transaction.set(integer.writer(), 2).unwrap();
    transaction.set(local.writer(), 20).unwrap();
    assert!(matches!(
        transaction.commit_unless_cancelled(Some(&cancelled)),
        Err(Error::TransactionAborted)
    ));
    assert_eq!(reader.cutoff(), first);
    assert_eq!(integer.read().unwrap(), 1);
    assert_eq!(local.read().unwrap(), 0);
    let mut second = bindings.transaction();
    second.set(integer.writer(), 1).unwrap();
    let second = second.commit_versioned().unwrap();
    assert_eq!(second, first + 1);
    assert!(!receipt.transmitted(0, second));
    reader.close();
    reader.confirm(second);
    assert!(receipt.closed());
    assert_eq!(reader.pending(0, second), None);
    drop(reader);
    assert!(receipt.transmitted(0, first));
    assert!(!receipt.transmitted(0, second));
    assert!(matches!(integer.write(3), Err(Error::OutputClosed)));
    assert!(matches!(
        receipt.write_closed(local.writer(), 3),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        receipt.write_closed(integer.writer(), -2),
        Err(Error::InvalidValue(_))
    ));
    receipt.write_closed(integer.writer(), 3).unwrap();
    assert_eq!(integer.read().unwrap(), 3);
    assert!(!receipt.transmitted(0, second));
    assert!(!receipt.transmitted(0, second + 1));
    assert!(matches!(
        bindings.output_handoff(&[]),
        Err(Error::OutputBusy)
    ));
    local.write(4).unwrap();
    let old = receipt.clone();
    drop(receipt);
    assert!(matches!(
        bindings.output_handoff(&[]),
        Err(Error::OutputBusy)
    ));
    drop(old);
    let (reader, receipt) = bindings.output_handoff(&["/outputs/integer"]).unwrap();
    let (_, initial_version) = reader.initial(0);
    assert_eq!(reader.initial(0), (3, second + 1));
    assert!(!receipt.transmitted(0, first));
    assert!(!receipt.transmitted(0, initial_version));
    drop(receipt);
    integer.write(4).unwrap();
    drop(reader);
    registry.remove("/outputs").unwrap();
    assert!(matches!(
        bindings.output_handoff(&["/outputs/integer"]),
        Err(Error::StaleHandle(_))
    ));
}

/** Race compatible and incompatible producers against the single mapped slot budget. */
#[test]
fn concurrent_transactions_admit_disjoint_updates_and_reject_overlap_atomically() {
    let (_, _, bindings) = fixture();
    let digital = bindings.read_write::<bool>("/outputs/digital").unwrap();
    let integer = bindings.read_write::<i64>("/outputs/integer").unwrap();
    let numeric = bindings.read_write::<f64>("/outputs/numeric").unwrap();
    let (mut reader, receipt) = bindings
        .output_handoff(&["/outputs/digital", "/outputs/integer", "/outputs/numeric"])
        .unwrap();
    let mut first = bindings.transaction();
    first.set(digital.writer(), true).unwrap();
    first.set(integer.writer(), 10).unwrap();
    let mut second = bindings.transaction();
    second.set(numeric.writer(), 20.0).unwrap();
    let barrier = Barrier::new(2);
    let (first, second) = std::thread::scope(|scope| {
        let first = scope.spawn(|| {
            barrier.wait();
            first.commit_versioned()
        });
        let second = scope.spawn(|| {
            barrier.wait();
            second.commit_versioned()
        });
        (
            first.join().unwrap().unwrap(),
            second.join().unwrap().unwrap(),
        )
    });
    let cutoff = reader.cutoff();
    assert_eq!(reader.pending(0, cutoff), Some((1, first)));
    assert_eq!(reader.pending(1, cutoff), Some((10, first)));
    assert_eq!(
        reader.pending(2, cutoff),
        Some((20.0_f64.to_bits(), second))
    );
    reader.confirm(cutoff);
    assert!(receipt.transmitted(0, first));
    assert!(receipt.transmitted(2, second));

    let mut first = bindings.transaction();
    first.set(digital.writer(), false).unwrap();
    first.set(integer.writer(), 11).unwrap();
    let mut second = bindings.transaction();
    second.set(integer.writer(), 12).unwrap();
    second.set(numeric.writer(), 21.0).unwrap();
    let (first, second) = std::thread::scope(|scope| {
        let first = scope.spawn(|| {
            barrier.wait();
            first.commit_versioned()
        });
        let second = scope.spawn(|| {
            barrier.wait();
            second.commit_versioned()
        });
        (first.join().unwrap(), second.join().unwrap())
    });
    let cutoff = reader.cutoff();
    match (first, second) {
        (Ok(version), Err(Error::OutputBusy)) => {
            assert_eq!(reader.pending(0, cutoff), Some((0, version)));
            assert_eq!(reader.pending(1, cutoff), Some((11, version)));
            assert_eq!(reader.pending(2, cutoff), None);
            assert_eq!(numeric.read().unwrap(), 20.0);
        }
        (Err(Error::OutputBusy), Ok(version)) => {
            assert_eq!(reader.pending(0, cutoff), None);
            assert_eq!(reader.pending(1, cutoff), Some((12, version)));
            assert_eq!(
                reader.pending(2, cutoff),
                Some((21.0_f64.to_bits(), version))
            );
            assert!(digital.read().unwrap());
        }
        outcomes => panic!("unexpected concurrent outcomes: {outcomes:?}"),
    }
}

/** Race continuous publication with cutoff reads and confirmation, including fan-out. */
#[test]
fn cyclic_reader_never_observes_partial_or_overwritten_versions() {
    const COUNT: i64 = 10_000;
    let (_, _, bindings) = fixture();
    let integer = bindings.write::<i64>("/outputs/integer").unwrap();
    let numeric = bindings.write::<f64>("/outputs/numeric").unwrap();
    let (mut reader, receipt) = bindings
        .output_handoff(&["/outputs/integer", "/outputs/numeric", "/outputs/integer"])
        .unwrap();
    std::thread::scope(|scope| {
        let producer = scope.spawn(|| {
            for value in 1..=COUNT {
                loop {
                    let mut batch = bindings.transaction();
                    batch.set(&integer, value).unwrap();
                    batch.set(&numeric, -(value as f64)).unwrap();
                    match batch.commit_versioned() {
                        Ok(version) => {
                            assert_eq!(version, value as u64);
                            break;
                        }
                        Err(Error::OutputBusy) => std::thread::yield_now(),
                        other => panic!("unexpected write result {other:?}"),
                    }
                }
            }
        });
        for value in 1..=COUNT {
            loop {
                let cutoff = reader.cutoff();
                let Some((bits, version)) = reader.pending(0, cutoff) else {
                    assert_eq!(reader.pending(1, cutoff), None);
                    assert_eq!(reader.pending(2, cutoff), None);
                    std::thread::yield_now();
                    continue;
                };
                assert_eq!((bits, version), (value as u64, value as u64));
                assert_eq!(
                    reader.pending(1, cutoff),
                    Some(((-(value as f64)).to_bits(), version))
                );
                assert_eq!(reader.pending(2, cutoff), Some((bits, version)));
                assert!(!receipt.transmitted(0, version));
                reader.confirm(cutoff);
                assert!(receipt.transmitted(0, version));
                assert!(receipt.transmitted(1, version));
                assert_eq!(reader.pending(0, cutoff), None);
                assert_eq!(reader.pending(1, cutoff), None);
                break;
            }
        }
        producer.join().unwrap();
    });
    assert!(receipt.transmitted(0, 1));
    assert!(receipt.transmitted(2, COUNT as u64));
}

/** Validate mapping permissions, availability, phase, external writes and resets. */
#[test]
fn mapping_validation_and_external_writes_use_the_same_admission_rules() {
    let registry = Registry::new();
    let owner = registry.authority();
    let external = registry.external_authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::<bool>::uninitialized("/missing")
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&owner)
            .allow_write(&owner),
    );
    component.declare(
        StateDefinition::new("/external", 0_i64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadWrite)
            .write_policy(WritePolicy::WhileIdle)
            .allow_read(&owner)
            .allow_write(&external),
    );
    component.declare(
        StateDefinition::new("/unsupported", 0_u64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&owner),
    );
    component.declare(
        StateDefinition::new("/private", false)
            .lifetime(StateLifetime::Runtime)
            .allow_read(&owner),
    );
    component.require_read_write::<bool>("/missing");
    component.require_read::<i64>("/external");
    component.require_read::<u64>("/unsupported");
    component.require_read::<bool>("/private");
    let mut external_component = Component::default();
    external_component.require_write::<i64>("/external");
    let mut schema = StateSchema::default();
    let owner_id = schema.add(&owner, component);
    let external_id = schema.add(&external, external_component);
    let linked = registry.link(schema).unwrap();
    let owner = linked.bindings(owner_id).unwrap();
    let external = linked.bindings(external_id).unwrap();
    let missing = owner.read_write::<bool>("/missing").unwrap();
    let external_writer = external.write::<i64>("/external").unwrap();
    let external_reader = owner.read::<i64>("/external").unwrap();
    assert!(matches!(
        owner.output_handoff(&["/missing"]),
        Err(Error::UninitializedValue(_))
    ));
    assert!(matches!(
        owner.output_handoff(&["/external", "/unsupported"]),
        Err(Error::TypeMismatch(_))
    ));
    assert!(matches!(
        owner.output_handoff(&["/private"]),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        external.output_handoff(&["/external"]),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        owner.output_handoff(&["invalid"]),
        Err(Error::InvalidPath(_))
    ));
    missing.write(true).unwrap();
    let (mut reader, _) = owner.output_handoff(&["/missing", "/external"]).unwrap();
    assert_eq!(reader.initial(0), (1, 1));
    assert_eq!(reader.initial(1), (0, 0));
    registry.set_phase(Phase::Idle).unwrap();
    let mut phased = external.transaction();
    phased.set(&external_writer, 1).unwrap();
    phased.set(missing.writer(), false).unwrap();
    registry.set_phase(Phase::Active).unwrap();
    assert!(matches!(phased.commit(), Err(Error::InvalidWritePhase(_))));
    assert!(missing.read().unwrap());
    assert_eq!(external_reader.read().unwrap(), 0);
    assert_eq!(reader.cutoff(), 1);
    registry.set_phase(Phase::Idle).unwrap();
    let mut transaction = external.transaction();
    transaction.set(&external_writer, 2).unwrap();
    let version = transaction.commit_versioned().unwrap();
    assert_eq!(version, 2);
    assert!(matches!(external_writer.write(3), Err(Error::OutputBusy)));
    assert_eq!(external_reader.read().unwrap(), 2);
    assert_eq!(reader.pending(1, reader.cutoff()), Some((2, version)));
    reader.confirm(reader.cutoff());
    // Reset cannot withdraw a value required by an active mapping.
    assert!(matches!(
        linked.reset(StateLifetime::Runtime),
        Err(Error::UninitializedValue(_))
    ));
    assert_eq!(reader.cutoff(), version);
    assert_eq!(external_reader.read().unwrap(), 2);
    assert!(missing.read().unwrap());
    drop(reader);
    let (reader, receipt) = owner.output_handoff(&[]).unwrap();
    external_writer.write(3).unwrap();
    assert_eq!(external_reader.read().unwrap(), 3);
    drop(reader);
    assert!(receipt.closed());
    external_writer.write(4).unwrap();
    linked.reset(StateLifetime::Runtime).unwrap();
    assert!(matches!(missing.read(), Err(Error::UninitializedValue(_))));
    assert_eq!(external_reader.read().unwrap(), 0);
}
