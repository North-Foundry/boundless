use boundless_state::{
    Access, Component, Error, Phase, Registry, StateDefinition, StateLifetime, StateSchema,
    WritePolicy,
};

/**
 * Check coherent snapshots, capability boundaries and process input clearing.
 */
#[test]
fn process_bindings_preserve_snapshot_and_availability() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::<f64>::uninitialized("/input")
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::ReadWrite)
            .range(-1.0, 1.0)
            .allow_read(&owner)
            .allow_write(&owner),
    );
    component.declare(
        StateDefinition::new("/output", 1_i64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&owner)
            .allow_write(&owner),
    );
    component.require_read_write::<f64>("/input");
    component.require_read_write::<i64>("/output");
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    assert!(bindings.belongs_to(&registry.clone()));
    assert!(!bindings.belongs_to(&Registry::new()));
    bindings.validate_input("/input").unwrap();
    bindings.validate_output("/output").unwrap();
    assert!(bindings.validate_output("/input").is_err());
    assert!(bindings.validate_input("/output").is_err());

    let input = bindings.read_write::<f64>("/input").unwrap();
    let output = bindings.read_write::<i64>("/output").unwrap();
    let missing = bindings.snapshot().unwrap();
    assert!(matches!(
        missing.read(input.reader()),
        Err(Error::UninitializedValue(_))
    ));
    assert!(matches!(
        input.writer().validate(&2.0),
        Err(Error::InvalidValue(_))
    ));
    input.writer().validate(&0.5).unwrap();
    let mut transaction = bindings.transaction();
    transaction.set(input.writer(), 0.5).unwrap();
    transaction.set(output.writer(), 2).unwrap();
    transaction.commit().unwrap();
    let snapshot = bindings.snapshot().unwrap();
    let mut transaction = bindings.transaction();
    transaction.clear(input.writer()).unwrap();
    transaction.set(output.writer(), 3).unwrap();
    transaction.commit().unwrap();
    assert_eq!(snapshot.read(input.reader()).unwrap(), 0.5);
    assert_eq!(snapshot.read(output.reader()).unwrap(), 2);
    let current = bindings.snapshot().unwrap();
    assert!(matches!(
        current.read(input.reader()),
        Err(Error::UninitializedValue(_))
    ));
    assert_eq!(current.read(output.reader()).unwrap(), 3);
    let mut transaction = bindings.transaction();
    assert!(transaction.clear(output.writer()).is_err());
    assert!(matches!(
        transaction.commit(),
        Err(Error::TransactionAborted)
    ));
    registry.remove("/input").unwrap();
    assert!(matches!(bindings.snapshot(), Err(Error::StaleHandle(_))));
    assert_eq!(snapshot.read(input.reader()).unwrap(), 0.5);
}

/**
 * Verify that multiple writer identities and phase restrictions reject mapping.
 */
#[test]
fn input_mapping_requires_one_unrestricted_writer() {
    let registry = Registry::new();
    let owner = registry.authority();
    let other = registry.authority();
    let mut component = Component::default();
    for (path, policy, shared) in [
        ("/shared", WritePolicy::Anytime, true),
        ("/phased", WritePolicy::WhileIdle, false),
    ] {
        let mut definition = StateDefinition::<bool>::uninitialized(path)
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::WriteOnly)
            .write_policy(policy)
            .allow_write(&owner);
        if shared {
            definition = definition.allow_write(&other);
        }
        component.declare(definition);
        component.require_write::<bool>(path);
    }
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    assert!(bindings.validate_input("/shared").is_err());
    assert!(bindings.validate_input("/phased").is_err());
    let writer = bindings.write::<bool>("/phased").unwrap();
    registry.set_phase(Phase::Idle).unwrap();
    writer.write(true).unwrap();
    let mut transaction = bindings.transaction();
    transaction.clear(&writer).unwrap();
    registry.set_phase(Phase::Active).unwrap();
    assert!(matches!(
        transaction.commit(),
        Err(Error::InvalidWritePhase(_))
    ));
    registry.set_phase(Phase::Idle).unwrap();
    let mut transaction = bindings.transaction();
    transaction.clear(&writer).unwrap();
    transaction.commit().unwrap();
}

/**
 * Verify that snapshots reject handles outside their readable grants.
 */
#[test]
fn snapshot_rejects_ungranted_and_foreign_handles() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut provider = Component::default();
    provider.declare(StateDefinition::new("/a", 1_i64).allow_read(&owner));
    provider.declare(StateDefinition::new("/b", 2_i64).allow_read(&owner));
    let mut first = Component::default();
    first.require_read::<i64>("/a");
    let mut second = Component::default();
    second.require_read::<i64>("/b");
    let mut schema = StateSchema::default();
    schema.add(&owner, provider);
    let first_id = schema.add(&owner, first);
    let second_id = schema.add(&owner, second);
    let linked = registry.link(schema).unwrap();
    let first = linked.bindings(first_id).unwrap();
    let second = linked
        .bindings(second_id)
        .unwrap()
        .read::<i64>("/b")
        .unwrap();
    assert!(matches!(
        first.snapshot().unwrap().read(&second),
        Err(Error::AccessDenied(_))
    ));

    let foreign = Registry::new();
    let owner = foreign.authority();
    let mut component = Component::default();
    component.declare(StateDefinition::new("/a", 3_i64).allow_read(&owner));
    component.require_read::<i64>("/a");
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = foreign.link(schema).unwrap();
    let handle = linked.bindings(id).unwrap().read::<i64>("/a").unwrap();
    assert!(matches!(
        first.snapshot().unwrap().read(&handle),
        Err(Error::ForeignHandle)
    ));
}

/**
 * Verify runtime writer requirements and reject removed or replaced registrations.
 */
#[test]
fn mapping_validators_check_live_registrations() {
    let registry = Registry::new();
    let owner = registry.authority();
    let other = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::<bool>::uninitialized("/input")
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::WriteOnly)
            .allow_write(&owner),
    );
    component.declare(
        StateDefinition::new("/output", true)
            .lifetime(StateLifetime::Configuration)
            .external_access(Access::ReadOnly)
            .allow_read(&owner),
    );
    component.declare(
        StateDefinition::new("/runtime", 1_i64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_write(&owner),
    );
    component.declare(
        StateDefinition::new("/shared", 1_i64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_write(&owner)
            .allow_write(&other),
    );
    component.declare(
        StateDefinition::new("/phased", 1_i64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .write_policy(WritePolicy::WhileIdle)
            .allow_write(&owner),
    );
    component.declare(
        StateDefinition::new("/writable", 1_i64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadWrite)
            .allow_write(&owner),
    );
    component.require_write::<bool>("/input");
    component.require_read::<bool>("/output");
    for path in ["/runtime", "/shared", "/phased", "/writable"] {
        component.require_write::<i64>(path);
    }
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    bindings.validate_input("/input").unwrap();
    bindings.validate_output("/output").unwrap();
    bindings.validate_runtime_writer("/runtime").unwrap();
    for path in ["/input", "/output", "/shared", "/phased", "/writable"] {
        assert!(matches!(
            bindings.validate_runtime_writer(path),
            Err(Error::AccessDenied(_))
        ));
    }
    for path in ["/input", "/output", "/runtime"] {
        registry.remove(path).unwrap();
    }
    let mut replacement = Component::default();
    replacement.declare(
        StateDefinition::new("/runtime", 2_i64)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_write(&owner),
    );
    let mut schema = StateSchema::default();
    schema.add(&owner, replacement);
    registry.link(schema).unwrap();
    assert!(matches!(
        bindings.validate_input("/input"),
        Err(Error::StaleHandle(_))
    ));
    assert!(matches!(
        bindings.validate_output("/output"),
        Err(Error::StaleHandle(_))
    ));
    assert!(matches!(
        bindings.validate_runtime_writer("/runtime"),
        Err(Error::StaleHandle(_))
    ));
}

/**
 * Equal requests are distinct writes while unrelated leaves keep their IDs.
 */
#[test]
fn snapshots_pair_values_with_exact_transaction_ids() {
    let registry = Registry::new();
    assert!(registry.same_registry(&registry.clone()));
    assert!(!registry.same_registry(&Registry::new()));
    let owner = registry.authority();
    let mut component = Component::default();
    for path in ["/left", "/right"] {
        component.declare(
            StateDefinition::new(path, false)
                .allow_read(&owner)
                .allow_write(&owner),
        );
        component.require_read_write::<bool>(path);
    }
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let left = bindings.read_write::<bool>("/left").unwrap();
    let right = bindings.read_write::<bool>("/right").unwrap();
    let mut batch = bindings.transaction();
    batch.set(left.writer(), true).unwrap();
    batch.set(right.writer(), true).unwrap();
    let first = batch.commit_versioned().unwrap();
    assert_ne!(first, 0);
    let before = bindings.snapshot().unwrap();
    let mut repeat = bindings.transaction();
    repeat.set(left.writer(), true).unwrap();
    let second = repeat.commit_versioned().unwrap();
    let mut cancelled = bindings.transaction();
    cancelled.set(left.writer(), false).unwrap();
    cancelled.set(right.writer(), false).unwrap();
    let revoked = std::sync::atomic::AtomicBool::new(true);
    assert!(cancelled.commit_unless_cancelled(Some(&revoked)).is_err());
    assert!(second > first);
    let after = bindings.snapshot().unwrap();
    left.write(false).unwrap();
    assert_eq!(before.read_versioned(left.reader()).unwrap(), (true, first));
    assert_eq!(after.read_versioned(left.reader()).unwrap(), (true, second));
    assert_eq!(after.read_versioned(right.reader()).unwrap(), (true, first));
    let (value, version) = bindings
        .snapshot()
        .unwrap()
        .read_versioned(left.reader())
        .unwrap();
    assert!(!value);
    assert!(version > second);
}
