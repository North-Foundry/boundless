use boundless_state::{
    Access, Component, Error, Phase, Registry, StateDefinition, StateSchema, WritePolicy,
};
use serde_json::json;
use std::sync::{Arc, Barrier};
use std::thread;

#[test]
/**
 * Verify that declarations and requirements alone grant no access.
 */
fn access_requires_both_a_grant_and_a_requirement() {
    let registry = Registry::new();
    let owner = registry.authority();
    let reader = registry.authority();
    let writer = registry.authority();
    let outsider = registry.authority();
    let mut provider = Component::default();
    provider.declare(
        StateDefinition::new("/mode", 1_i32)
            .allow_read(&reader)
            .allow_write(&writer),
    );
    let mut read_component = Component::default();
    read_component.require_read::<i32>("/mode");
    let mut write_component = Component::default();
    write_component.require_write::<i32>("/mode");
    let mut schema = StateSchema::default();
    let provider_id = schema.add(&owner, provider);
    let read_id = schema.add(&reader, read_component);
    let write_id = schema.add(&writer, write_component);
    let outsider_id = schema.add(&outsider, Component::default());
    let linked = registry.link(schema).unwrap();
    let provider = linked.bindings(provider_id).unwrap();
    let reader = linked.bindings(read_id).unwrap();
    let writer = linked.bindings(write_id).unwrap();
    let outsider = linked.bindings(outsider_id).unwrap();
    assert!(matches!(
        provider.read::<i32>("/mode"),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        provider.write::<i32>("/mode"),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        outsider.read::<i32>("/mode"),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        outsider.write::<i32>("/mode"),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        reader.write::<i32>("/mode"),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        writer.read::<i32>("/mode"),
        Err(Error::AccessDenied(_))
    ));
    let read = reader.read::<i32>("/mode").unwrap();
    let write = writer.write::<i32>("/mode").unwrap();
    write.write(2).unwrap();
    assert_eq!(read.read().unwrap(), 2);
    assert!(matches!(
        reader.read_write::<i32>("/mode"),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        writer.read_write::<i32>("/mode"),
        Err(Error::AccessDenied(_))
    ));
}

/**
 * Multiple consumers may share the same writer identity. Even with that
 * identity, a provider without a requirement gets no writer.
 */
#[test]
fn shared_authority_does_not_replace_component_requirements() {
    let registry = Registry::new();
    let program = registry.authority();
    let mut provider = Component::default();
    provider.declare(StateDefinition::new("/value", 7_i32).allow_write(&program));
    let mut schema = StateSchema::default();
    let consumers = [0, 1].map(|_| {
        let mut consumer = Component::default();
        consumer.require_write::<i32>("/value");
        schema.add(&program, consumer)
    });
    let owner = schema.add(&program, provider);
    let linked = registry.link(schema).unwrap();
    for (id, value) in consumers.into_iter().zip([11, 13]) {
        linked
            .bindings(id)
            .unwrap()
            .write::<i32>("/value")
            .unwrap()
            .write(value)
            .unwrap();
        assert_eq!(registry.read("/value").unwrap(), value);
    }
    assert!(matches!(
        linked.bindings(owner).unwrap().write::<i32>("/value"),
        Err(Error::AccessDenied(_))
    ));
}

#[test]
/**
 * Verify foreign handles poison transactions without publishing earlier changes.
 */
fn foreign_handles_abort_authorized_transactions() {
    let first = Registry::new();
    let second = Registry::new();
    let first_authority = first.authority();
    let second_authority = second.authority();
    let mut first_component = Component::default();
    first_component.declare(StateDefinition::new("/value", 1_i32).allow_write(&first_authority));
    first_component.require_write::<i32>("/value");
    let mut second_component = Component::default();
    second_component.declare(StateDefinition::new("/value", 9_i32).allow_write(&second_authority));
    second_component.require_write::<i32>("/value");
    let mut first_schema = StateSchema::default();
    let first_id = first_schema.add(&first_authority, first_component);
    let mut second_schema = StateSchema::default();
    let second_id = second_schema.add(&second_authority, second_component);
    let first_link = first.link(first_schema).unwrap();
    let second_link = second.link(second_schema).unwrap();
    let first_bindings = first_link.bindings(first_id).unwrap();
    let second_bindings = second_link.bindings(second_id).unwrap();
    let a = first_bindings.write::<i32>("/value").unwrap();
    let b = second_bindings.write::<i32>("/value").unwrap();
    let mut tx = first_bindings.transaction();
    tx.set(&a, 2).unwrap();
    assert!(matches!(tx.set(&b, 10), Err(Error::ForeignHandle)));
    assert!(tx.commit().is_err());
    assert_eq!(first.read("/value").unwrap(), json!(1));
    assert_eq!(second.read("/value").unwrap(), json!(9));
}

#[test]
/**
 * Verify removal and replacement invalidate previously issued capabilities.
 */
fn removed_and_replaced_registrations_leave_handles_stale() {
    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/value", 1_i32)
            .allow_write(&authority)
            .allow_read(&authority),
    );
    component.require_read_write::<i32>("/value");
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let handle = bindings.read_write::<i32>("/value").unwrap();
    let mut tx = bindings.transaction();
    tx.set(handle.writer(), 2).unwrap();
    registry.remove("/value").unwrap();
    assert!(matches!(handle.read(), Err(Error::StaleHandle(_))));
    registry.register("/value", 42_i32).unwrap();
    assert!(matches!(handle.write(3), Err(Error::StaleHandle(_))));
    assert!(tx.commit().is_err());
    assert_eq!(registry.read("/value").unwrap(), json!(42));
}

#[test]
/**
 * Verify value constraints reject single writes and atomic batches.
 */
fn validation_rejects_invalid_values_without_partial_updates() {
    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    component.declare(StateDefinition::new("/a", 0.0_f64).allow_write(&authority));
    component.declare(
        StateDefinition::new("/b", 0.0_f64)
            .range(-1.0, 1.0)
            .allow_write(&authority),
    );
    component.require_write::<f64>("/a");
    component.require_write::<f64>("/b");
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let a = bindings.write::<f64>("/a").unwrap();
    let b = bindings.write::<f64>("/b").unwrap();
    b.write(-1.0).unwrap();
    b.write(1.0).unwrap();
    assert!(b.write(1.01).is_err());
    assert!(b.write(f64::NAN).is_err());
    assert!(b.write(f64::INFINITY).is_err());
    let mut tx = bindings.transaction();
    tx.set(&a, 5.0).unwrap();
    let _ = tx.set(&b, -2.0);
    assert!(tx.commit().is_err());
    assert_eq!(registry.read("/a").unwrap(), json!(0.0));
    assert_eq!(registry.read("/b").unwrap(), json!(1.0));
}

#[test]
/**
 * Verify external write authority requires both exposure and an explicit grant.
 */
fn external_authority_does_not_override_access_mode_or_grants() {
    let registry = Registry::new();
    let external = registry.external_authority();
    let mut provider = Component::default();
    provider.declare(
        StateDefinition::new("/allowed", 1_i32)
            .external_access(Access::ReadWrite)
            .allow_write(&external),
    );
    provider.declare(StateDefinition::new("/forbidden", 2_i32).external_access(Access::ReadWrite));
    provider.declare(
        StateDefinition::new("/readonly", 3_i32)
            .external_access(Access::ReadOnly)
            .allow_write(&external),
    );
    let mut consumer = Component::default();
    consumer.require_read_write::<i32>("/allowed");
    let mut schema = StateSchema::default();
    schema.add(&registry.authority(), provider);
    let id = schema.add(&external, consumer);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let value = bindings.read_write::<i32>("/allowed").unwrap();
    value.write(8).unwrap();
    assert_eq!(value.read().unwrap(), 8);
    assert!(matches!(
        bindings.write::<i32>("/forbidden"),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        bindings.write::<i32>("/readonly"),
        Err(Error::AccessDenied(_))
    ));
}

#[test]
/**
 * Verify write policies use the trusted current phase at application time.
 */
fn phase_changes_between_staging_and_commit_reject_the_whole_transaction() {
    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/config", 0_i32)
            .write_policy(WritePolicy::ConfigurationOnly)
            .allow_write(&authority),
    );
    component.declare(
        StateDefinition::new("/idle", 0_i32)
            .write_policy(WritePolicy::WhileIdle)
            .allow_write(&authority),
    );
    component.declare(StateDefinition::new("/any", 0_i32).allow_write(&authority));
    for path in ["/config", "/idle", "/any"] {
        component.require_write::<i32>(path);
    }
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let config = bindings.write::<i32>("/config").unwrap();
    let idle = bindings.write::<i32>("/idle").unwrap();
    let anytime = bindings.write::<i32>("/any").unwrap();
    config.write(1).unwrap();
    registry.set_phase(Phase::Idle).unwrap();
    assert!(matches!(config.write(2), Err(Error::InvalidWritePhase(_))));
    idle.write(1).unwrap();
    let mut tx = bindings.transaction();
    tx.set(&anytime, 5).unwrap();
    tx.set(&idle, 2).unwrap();
    let gate = Arc::new(Barrier::new(2));
    let other_gate = Arc::clone(&gate);
    let other_registry = registry.clone();
    let phase_owner = thread::spawn(move || {
        other_registry.set_phase(Phase::Active).unwrap();
        other_gate.wait();
    });
    gate.wait();
    assert!(matches!(tx.commit(), Err(Error::InvalidWritePhase(_))));
    phase_owner.join().unwrap();
    assert_eq!(registry.read("/any").unwrap(), json!(0));
    assert_eq!(registry.read("/idle").unwrap(), json!(1));
    assert!(matches!(idle.write(3), Err(Error::InvalidWritePhase(_))));
    anytime.write(9).unwrap();
    registry.set_phase(Phase::Configuration).unwrap();
    config.write(4).unwrap();
}

#[test]
/**
 * Verify generic concurrent snapshots never observe a partial authorized batch.
 */
fn concurrent_read_many_observes_atomic_authorized_transactions() {
    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    component.declare(StateDefinition::new("/left", 0_u64).allow_write(&authority));
    component.declare(StateDefinition::new("/right", 0_u64).allow_write(&authority));
    component.require_write::<u64>("/left");
    component.require_write::<u64>("/right");
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap().clone();
    let left = bindings.write::<u64>("/left").unwrap();
    let right = bindings.write::<u64>("/right").unwrap();
    let gate = Arc::new(Barrier::new(2));
    let writer_gate = Arc::clone(&gate);
    let writer = thread::spawn(move || {
        writer_gate.wait();
        for value in 1..=2000 {
            let mut tx = bindings.transaction();
            tx.set(&left, value).unwrap();
            tx.set(&right, value).unwrap();
            tx.commit().unwrap();
        }
    });
    gate.wait();
    let paths = [String::from("/left"), String::from("/right")];
    for _ in 0..2000 {
        let snapshot = registry.read_many(&paths).unwrap();
        assert_eq!(snapshot["/left"], snapshot["/right"]);
    }
    writer.join().unwrap();
    assert_eq!(registry.read("/left").unwrap(), json!(2000));
}

#[test]
/**
 * Verify that identities from another registry cannot authorize declarations.
 */
fn foreign_authorities_are_rejected_during_linking() {
    let registry = Registry::new();
    let foreign = Registry::new().authority();
    let mut component = Component::default();
    component.declare(StateDefinition::new("/value", 1_i32).allow_write(&foreign));
    let mut schema = StateSchema::default();
    schema.add(&registry.authority(), component);
    assert!(matches!(registry.link(schema), Err(Error::ForeignHandle)));
    assert!(matches!(
        registry.read("/value"),
        Err(Error::MissingPath(_))
    ));
}

#[test]
/**
 * Verify that external identities cannot write internal leaves even when granted.
 */
fn external_identity_cannot_write_internal_state() {
    let registry = Registry::new();
    let external = registry.external_authority();
    let mut provider = Component::default();
    provider.declare(StateDefinition::new("/internal", 1_i32).allow_write(&external));
    let mut consumer = Component::default();
    consumer.require_write::<i32>("/internal");
    let mut schema = StateSchema::default();
    schema.add(&registry.authority(), provider);
    schema.add(&external, consumer);
    assert!(matches!(registry.link(schema), Err(Error::AccessDenied(_))));
    assert!(matches!(
        registry.read("/internal"),
        Err(Error::MissingPath(_))
    ));
}

#[test]
/**
 * Verify typed bindings reject reinterpretation and enforce enumerated values.
 */
fn bindings_preserve_types_and_allowed_values() {
    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/mode", 1_i32)
            .allowed([1, 3])
            .allow_read(&authority)
            .allow_write(&authority),
    );
    component.require_read_write::<i32>("/mode");
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    assert!(matches!(
        bindings.read::<u32>("/mode"),
        Err(Error::TypeMismatch(_))
    ));
    assert!(matches!(
        bindings.write::<u32>("/mode"),
        Err(Error::TypeMismatch(_))
    ));
    let mode = bindings.read_write::<i32>("/mode").unwrap();
    mode.write(3).unwrap();
    assert!(matches!(mode.write(2), Err(Error::InvalidValue(_))));
    assert_eq!(mode.read().unwrap(), 3);
}

#[test]
/**
 * Verify externally writable leaves still require a write grant at link time.
 */
fn external_writes_require_visibility_and_a_grant() {
    for grant_but_readonly in [false, true] {
        let registry = Registry::new();
        let external = registry.external_authority();
        let mut provider = Component::default();
        let definition = StateDefinition::new("/value", 1_i32);
        provider.declare(if grant_but_readonly {
            definition
                .external_access(Access::ReadOnly)
                .allow_write(&external)
        } else {
            definition.external_access(Access::ReadWrite)
        });
        let mut consumer = Component::default();
        consumer.require_write::<i32>("/value");
        let mut schema = StateSchema::default();
        schema.add(&registry.authority(), provider);
        schema.add(&external, consumer);
        assert!(matches!(registry.link(schema), Err(Error::AccessDenied(_))));
        assert!(matches!(
            registry.read("/value"),
            Err(Error::MissingPath(_))
        ));
    }
}
