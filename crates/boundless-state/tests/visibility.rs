use boundless_state::{
    Access, Component, Error, Phase, Registry, StateDefinition, StateLifetime, StateSchema,
};
use serde_json::json;
use std::collections::BTreeMap;

/**
 * Check that snapshots and deltas expose only externally readable state.
 */
#[test]
fn external_snapshots_and_deltas_filter_each_leaf() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    for (path, access) in [
        ("/machine/internal", Access::Internal),
        ("/machine/read", Access::ReadOnly),
        ("/machine/write", Access::WriteOnly),
        ("/machine/both", Access::ReadWrite),
        ("/machine/nested/secret", Access::Internal),
        ("/machine/nested/public", Access::ReadOnly),
    ] {
        component.declare(
            StateDefinition::new(path, 1_u64)
                .external_access(access)
                .allow_read(&owner)
                .allow_write(&owner),
        );
        component.require_write::<u64>(path);
    }
    registry.register("/machine/legacy", 99_u64).unwrap();
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let external = registry.external();

    let expected = json!({"machine": {"read": 1, "both": 1, "nested": {"public": 1}}});
    assert_eq!(external.read("/").unwrap(), expected);
    assert_eq!(
        external.read("/machine").unwrap(),
        json!({"read": 1, "both": 1, "nested": {"public": 1}})
    );
    for path in ["/machine/internal", "/machine/write", "/machine/legacy"] {
        assert!(external.read(path).is_err());
    }
    let values = external
        .read_many(&["/machine".into(), "/machine/read".into()])
        .unwrap();
    assert_eq!(values["/machine/read"], 1);
    assert_eq!(values["/machine"]["nested"], json!({"public": 1}));
    assert!(external.read_many(&["/machine/internal".into()]).is_err());
    assert!(matches!(
        external.read("/missing"),
        Err(Error::MissingPath(path)) if path == "/missing"
    ));

    let observer = external.observer();
    let snapshot = observer.observe(&["/".into(), "/machine".into()]).unwrap();
    assert_eq!(snapshot.payload, BTreeMap::from([("/".into(), expected)]));
    assert!(snapshot.removed.is_empty());

    let mut transaction = bindings.transaction();
    for path in [
        "/machine/internal",
        "/machine/read",
        "/machine/write",
        "/machine/both",
        "/machine/nested/secret",
        "/machine/nested/public",
    ] {
        transaction
            .set(&bindings.write::<u64>(path).unwrap(), 2)
            .unwrap();
    }
    transaction.commit().unwrap();
    let delta = observer.poll().unwrap();
    assert_eq!(
        delta.payload,
        BTreeMap::from([
            ("/machine/read".into(), json!(2)),
            ("/machine/both".into(), json!(2)),
            ("/machine/nested/public".into(), json!(2)),
        ])
    );
    assert!(delta.removed.is_empty());
    assert_eq!(observer.poll().unwrap(), Default::default());

    registry.remove("/machine").unwrap();
    let removed = observer.poll().unwrap();
    assert!(removed.payload.is_empty());
    assert_eq!(
        removed.removed,
        ["/machine/both", "/machine/nested/public", "/machine/read"]
    );
}

/**
 * Check visibility changes when a registration is replaced by a hidden leaf.
 */
#[test]
fn replacements_do_not_reveal_hidden_values_or_removals() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(StateDefinition::new("/node", 1_u64).external_access(Access::ReadOnly));
    let mut schema = StateSchema::default();
    schema.add(&owner, component);
    let _linked = registry.link(schema).unwrap();
    let external = registry.external();
    let observer = external.observer();
    let initial = observer.observe(&["/".into()]).unwrap();
    assert_eq!(initial.payload["/"], json!({"node": 1}));

    registry.remove("/node").unwrap();
    registry.register("/node", 2_u64).unwrap();
    let delta = observer.poll().unwrap();
    assert!(delta.payload.is_empty());
    assert_eq!(delta.removed, ["/node"]);
    registry.remove("/node").unwrap();
    let delta = observer.poll().unwrap();
    assert!(delta.payload.is_empty());
    assert!(delta.removed.is_empty());

    let mut component = Component::default();
    component.declare(StateDefinition::new("/node/child", 3_u64).external_access(Access::ReadOnly));
    let mut schema = StateSchema::default();
    schema.add(&owner, component);
    let _linked = registry.link(schema).unwrap();
    let delta = observer.poll().unwrap();
    assert_eq!(
        delta.payload,
        BTreeMap::from([("/node/child".into(), json!(3))])
    );
    assert!(delta.removed.is_empty());
}

/**
 * Check explicit lifetime resets and distinguish absent inputs from JSON null.
 */
#[test]
fn lifetime_resets_preserve_configuration_and_distinguish_null() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    for (path, lifetime) in [
        ("/configuration", StateLifetime::Configuration),
        ("/program", StateLifetime::Program),
        ("/runtime", StateLifetime::Runtime),
    ] {
        component.declare(
            StateDefinition::new(path, 1_u64)
                .lifetime(lifetime)
                .external_access(Access::ReadOnly)
                .allow_read(&owner)
                .allow_write(&owner),
        );
        component.require_read_write::<u64>(path);
    }
    for (path, lifetime) in [
        ("/input", StateLifetime::ProcessInput),
        ("/optional", StateLifetime::Program),
    ] {
        component.declare(
            StateDefinition::<Option<u64>>::uninitialized(path)
                .lifetime(lifetime)
                .external_access(Access::ReadOnly)
                .allow_read(&owner)
                .allow_write(&owner),
        );
        component.require_read_write::<Option<u64>>(path);
    }
    component.declare(StateDefinition::new("/null", None::<u64>).external_access(Access::ReadOnly));
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let configuration = bindings.read_write::<u64>("/configuration").unwrap();
    let program = bindings.read_write::<u64>("/program").unwrap();
    let runtime = bindings.read_write::<u64>("/runtime").unwrap();
    let input = bindings.read_write::<Option<u64>>("/input").unwrap();
    let optional = bindings.read_write::<Option<u64>>("/optional").unwrap();
    assert!(matches!(input.read(), Err(Error::UninitializedValue(_))));
    assert!(matches!(
        registry.read("/input"),
        Err(Error::UninitializedValue(_))
    ));
    assert!(matches!(
        registry.read("/missing"),
        Err(Error::MissingPath(_))
    ));
    assert_eq!(registry.read("/null").unwrap(), json!(null));
    assert_eq!(registry.read("/").unwrap().get("input"), None);

    configuration.write(2).unwrap();
    program.write(3).unwrap();
    runtime.write(4).unwrap();
    input.write(None).unwrap();
    optional.write(Some(5)).unwrap();
    assert_eq!(input.read().unwrap(), None);
    assert_eq!(registry.read("/input").unwrap(), json!(null));

    registry.set_phase(Phase::Active).unwrap();
    registry.set_phase(Phase::Idle).unwrap();
    registry.set_phase(Phase::Active).unwrap();
    assert_eq!(program.read().unwrap(), 3);
    linked.reset(StateLifetime::Program).unwrap();
    assert_eq!(configuration.read().unwrap(), 2);
    assert_eq!(program.read().unwrap(), 1);
    assert_eq!(runtime.read().unwrap(), 4);
    assert_eq!(input.read().unwrap(), None);
    assert!(matches!(optional.read(), Err(Error::UninitializedValue(_))));
    linked.reset(StateLifetime::Runtime).unwrap();
    assert_eq!(runtime.read().unwrap(), 1);
    linked.reset(StateLifetime::ProcessInput).unwrap();
    assert!(matches!(input.read(), Err(Error::UninitializedValue(_))));
    linked.reset(StateLifetime::Configuration).unwrap();
    assert_eq!(configuration.read().unwrap(), 1);
}

/**
 * Reject a process input with a fabricated initial value.
 */
#[test]
fn process_inputs_cannot_have_a_default() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(StateDefinition::new("/input", 0_u64).lifetime(StateLifetime::ProcessInput));
    let mut schema = StateSchema::default();
    schema.add(&owner, component);
    assert!(registry.link(schema).is_err());
    assert!(matches!(
        registry.read("/input"),
        Err(Error::MissingPath(_))
    ));
}

/**
 * An unavailable public input is absent until a real null sample is published.
 */
#[test]
fn external_input_snapshots_distinguish_unavailable_from_null() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::<Option<u64>>::uninitialized("/samples/input")
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::ReadOnly)
            .allow_write(&owner),
    );
    component
        .declare(StateDefinition::new("/samples/ready", true).external_access(Access::ReadOnly));
    component.require_write::<Option<u64>>("/samples/input");
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let writer = linked
        .bindings(id)
        .unwrap()
        .write::<Option<u64>>("/samples/input")
        .unwrap();
    let external = registry.external();
    let observer = external.observer();
    let initial = observer.observe(&["/samples".into()]).unwrap();
    assert_eq!(initial.payload["/samples"], json!({"ready": true}));
    assert!(external.read("/samples/input").is_err());

    writer.write(None).unwrap();
    let delta = observer.poll().unwrap();
    assert_eq!(
        delta.payload,
        BTreeMap::from([("/samples/input".into(), json!(null))])
    );
    assert_eq!(external.read("/samples/input").unwrap(), json!(null));
    linked.reset(StateLifetime::ProcessInput).unwrap();
    assert_eq!(external.read("/samples").unwrap(), json!({"ready": true}));
}

/**
 * Read public paths together while an authorized writer publishes paired values.
 */
#[test]
fn external_read_many_is_a_consistent_snapshot() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    for path in ["/pair/a", "/pair/b"] {
        component.declare(
            StateDefinition::new(path, 0_u64)
                .external_access(Access::ReadOnly)
                .allow_write(&owner),
        );
        component.require_write::<u64>(path);
    }
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let a = bindings.write::<u64>("/pair/a").unwrap();
    let b = bindings.write::<u64>("/pair/b").unwrap();
    let external = registry.external();
    std::thread::scope(|scope| {
        scope.spawn(|| {
            for value in 1..=500 {
                let mut transaction = bindings.transaction();
                transaction.set(&a, value).unwrap();
                transaction.set(&b, value).unwrap();
                transaction.commit().unwrap();
            }
        });
        for _ in 0..500 {
            let values = external
                .read_many(&["/pair/a".into(), "/pair/b".into()])
                .unwrap();
            assert_eq!(values["/pair/a"], values["/pair/b"]);
        }
    });
}

/**
 * A granted external writer can initialize a write-only channel without
 * obtaining typed or hierarchical read access. Stale reset is atomic.
 */
#[test]
fn write_only_publication_and_stale_reset() {
    let registry = Registry::new();
    let external = registry.external_authority();
    let mut provider = Component::default();
    for path in ["/hidden/a", "/hidden/b"] {
        provider.declare(
            StateDefinition::<f64>::uninitialized(path)
                .lifetime(StateLifetime::ProcessInput)
                .range(-1., 1.)
                .allow_write(&external)
                .external_access(Access::WriteOnly),
        );
    }
    let mut consumer = Component::default();
    consumer.require_write::<f64>("/hidden/a");
    let mut schema = StateSchema::default();
    schema.add(&registry.authority(), provider);
    let id = schema.add(&external, consumer);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let writer = bindings.write::<f64>("/hidden/a").unwrap();
    let view = registry.external();
    let observer = view.observer();
    observer.observe(&["/".to_owned()]).unwrap();
    writer.write(0.).unwrap();
    assert!(matches!(
        bindings.read::<f64>("/hidden/a"),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(view.read("/hidden"), Err(Error::MissingPath(_))));
    assert_eq!(observer.poll().unwrap(), Default::default());
    registry.remove("/hidden/b").unwrap();
    assert!(matches!(
        linked.reset(StateLifetime::ProcessInput),
        Err(Error::StaleHandle(_))
    ));
    assert_eq!(registry.read("/hidden/a").unwrap(), 0.);
}
