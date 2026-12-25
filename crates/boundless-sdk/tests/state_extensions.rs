use boundless_sdk::state::{
    Access, Component, Error, Phase, Registry, StateDefinition, StateLifetime, StateSchema,
    WritePolicy,
};

/**
 * Verify independent extensions share modal state and resolve their own dependencies
 * using only the SDK surface, regardless of component order.
 */
#[test]
fn independent_extensions_share_modal_state() {
    for reverse in [false, true] {
        let registry = Registry::new();
        let planner = registry.authority();
        let monitor = registry.authority();

        let mut planning = Component::default();
        planning.declare(
            StateDefinition::new("/motion/mode", 0_u32)
                .shared()
                .allowed([0, 1])
                .lifetime(StateLifetime::Program)
                .allow_read(&planner)
                .allow_write(&planner)
                .allow_read(&monitor),
        );
        planning.declare(
            StateDefinition::new("/motion/feed", 10.0_f64)
                .unit("mm/s")
                .range(0.0, 100.0)
                .allow_read(&planner),
        );
        planning.require_read_write::<u32>("/motion/mode");
        planning.require_read::<f64>("/motion/feed");

        let mut monitoring = Component::default();
        monitoring.declare(
            StateDefinition::new("/motion/mode", 0_u32)
                .shared()
                .allowed([0, 1])
                .lifetime(StateLifetime::Program)
                .allow_read(&planner)
                .allow_write(&planner)
                .allow_read(&monitor),
        );
        monitoring.declare(StateDefinition::new("/monitor/count", 0_u32).allow_write(&monitor));
        monitoring.require_read::<u32>("/motion/mode");
        monitoring.require_write::<u32>("/monitor/count");

        let mut schema = StateSchema::default();
        let (planning_id, monitoring_id) = if reverse {
            let monitoring_id = schema.add(&monitor, monitoring);
            (schema.add(&planner, planning), monitoring_id)
        } else {
            let planning_id = schema.add(&planner, planning);
            (planning_id, schema.add(&monitor, monitoring))
        };
        let linked = registry.link(schema).unwrap();
        let planning = linked.bindings(planning_id).unwrap();
        let monitoring = linked.bindings(monitoring_id).unwrap();
        let mode = planning.read_write::<u32>("/motion/mode").unwrap();
        let observed = monitoring.read::<u32>("/motion/mode").unwrap();
        let feed = planning.read::<f64>("/motion/feed").unwrap();
        let count = monitoring.write::<u32>("/monitor/count").unwrap();

        assert_eq!(feed.read().unwrap(), 10.0);
        mode.write(1).unwrap();
        assert_eq!(observed.read().unwrap(), 1);
        count.write(observed.read().unwrap()).unwrap();
        assert_eq!(registry.read("/monitor/count").unwrap(), 1);
        assert!(matches!(mode.write(2), Err(Error::InvalidValue(_))));
        assert_eq!(observed.read().unwrap(), 1);
        assert!(matches!(
            monitoring.write::<u32>("/motion/mode"),
            Err(Error::AccessDenied(_))
        ));
    }
}

/**
 * Verify SDK bindings enforce phase changes and atomic updates at commit.
 */
#[test]
fn extension_transaction_checks_phase_at_commit() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/settings/limit", 5_u32)
            .write_policy(WritePolicy::WhileIdle)
            .allow_write(&owner)
            .external_access(Access::ReadOnly),
    );
    component.declare(StateDefinition::new("/settings/count", 0_u32).allow_write(&owner));
    component.require_write::<u32>("/settings/limit");
    component.require_write::<u32>("/settings/count");
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let limit = bindings.write::<u32>("/settings/limit").unwrap();
    let count = bindings.write::<u32>("/settings/count").unwrap();

    registry.set_phase(Phase::Idle).unwrap();
    let mut transaction = bindings.transaction();
    transaction.set(&count, 1).unwrap();
    transaction.set(&limit, 6).unwrap();
    registry.set_phase(Phase::Active).unwrap();
    assert!(matches!(
        transaction.commit(),
        Err(Error::InvalidWritePhase(_))
    ));
    assert_eq!(registry.read("/settings/count").unwrap(), 0);
    assert_eq!(registry.read("/settings/limit").unwrap(), 5);
}
