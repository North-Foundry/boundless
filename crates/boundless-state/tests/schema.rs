use boundless_state::{
    Access, Component, Error, Registry, StateDefinition, StateLifetime, StateSchema, WritePolicy,
};
use serde::Serialize;

#[test]
/**
 * Verify compatible shared declarations resolve to one live registration.
 */
fn compatible_shared_declarations_share_a_value() {
    let registry = Registry::new();
    let first = registry.authority();
    let second = registry.authority();
    let mut a = Component::default();
    a.declare(
        StateDefinition::new("/motion/feed", 30.0_f64)
            .shared()
            .unit("mm/s")
            .range(0.0, 100.0)
            .lifetime(StateLifetime::Program)
            .external_access(Access::ReadOnly)
            .allow_read(&first)
            .allow_write(&first)
            .allow_read(&second),
    );
    a.require_read_write::<f64>("/motion/feed");
    let mut b = Component::default();
    b.declare(
        StateDefinition::new("/motion/feed", 30.0_f64)
            .shared()
            .unit("mm/s")
            .range(0.0, 100.0)
            .lifetime(StateLifetime::Program)
            .external_access(Access::ReadOnly)
            .allow_read(&first)
            .allow_write(&first)
            .allow_read(&second),
    );
    b.require_read::<f64>("/motion/feed");
    let mut schema = StateSchema::default();
    let a = schema.add(&first, a);
    let b = schema.add(&second, b);
    let linked = registry.link(schema).unwrap();
    let a = linked
        .bindings(a)
        .unwrap()
        .read_write::<f64>("/motion/feed")
        .unwrap();
    let b = linked
        .bindings(b)
        .unwrap()
        .read::<f64>("/motion/feed")
        .unwrap();
    assert_eq!(a.read().unwrap(), 30.0);
    a.write(42.0).unwrap();
    assert_eq!(b.read().unwrap(), 42.0);
    assert_eq!(registry.read("/motion/feed").unwrap(), 42.0);
    assert_eq!(
        registry.read("/motion").unwrap().as_object().unwrap().len(),
        1
    );
}

#[test]
/**
 * Verify incompatible shared declarations fail in either component order.
 */
fn shared_declarations_compare_all_properties() {
    for case in 0..8 {
        for reverse in [false, true] {
            let registry = Registry::new();
            let first = registry.authority();
            let second = registry.authority();
            let mut a = Component::default();
            let mut b = Component::default();
            a.declare(
                StateDefinition::new("/value", 2.0_f64)
                    .shared()
                    .unit("mm")
                    .range(0.0, 5.0),
            );
            match case {
                0 => b.declare(
                    StateDefinition::new("/value", 2_i64)
                        .shared()
                        .unit("mm")
                        .range(0, 5),
                ),
                1 => b.declare(
                    StateDefinition::new("/value", 3.0_f64)
                        .shared()
                        .unit("mm")
                        .range(0.0, 5.0),
                ),
                2 => b.declare(
                    StateDefinition::new("/value", 2.0_f64)
                        .shared()
                        .unit("cm")
                        .range(0.0, 5.0),
                ),
                3 => b.declare(
                    StateDefinition::new("/value", 2.0_f64)
                        .shared()
                        .unit("mm")
                        .range(0.0, 5.0)
                        .lifetime(StateLifetime::Runtime),
                ),
                4 => b.declare(
                    StateDefinition::new("/value", 2.0_f64)
                        .shared()
                        .unit("mm")
                        .range(0.0, 5.0)
                        .external_access(Access::ReadOnly),
                ),
                5 => b.declare(
                    StateDefinition::new("/value", 2.0_f64)
                        .shared()
                        .unit("mm")
                        .range(0.0, 4.0),
                ),
                6 => b.declare(
                    StateDefinition::new("/value", 2.0_f64)
                        .shared()
                        .unit("mm")
                        .range(0.0, 5.0)
                        .write_policy(WritePolicy::WhileIdle),
                ),
                7 => b.declare(
                    StateDefinition::new("/value", 2.0_f64)
                        .shared()
                        .unit("mm")
                        .range(0.0, 5.0)
                        .allowed([2.0, 3.0]),
                ),
                _ => unreachable!(),
            }
            let mut schema = StateSchema::default();
            if reverse {
                schema.add(&second, b);
                schema.add(&first, a);
            } else {
                schema.add(&first, a);
                schema.add(&second, b);
            }
            let error = registry.link(schema).err().expect("conflict must fail");
            assert!(
                matches!(
                    error,
                    Error::ConflictingDeclaration(_) | Error::TypeMismatch(_)
                ),
                "case {case}: {error}"
            );
            assert!(matches!(
                registry.read("/value"),
                Err(Error::MissingPath(_))
            ));
        }
    }
}

#[test]
/**
 * Verify shared declarations must agree on their explicit grants.
 */
fn shared_declarations_compare_grants() {
    for write in [false, true] {
        let registry = Registry::new();
        let first = registry.authority();
        let second = registry.authority();
        let grantee = registry.authority();
        let mut a = Component::default();
        let mut b = Component::default();
        let definition = StateDefinition::new("/value", 1_u32).shared();
        if write {
            a.declare(definition.allow_write(&grantee));
        } else {
            a.declare(definition.allow_read(&grantee));
        }
        b.declare(StateDefinition::new("/value", 1_u32).shared());
        let mut schema = StateSchema::default();
        schema.add(&first, a);
        schema.add(&second, b);
        assert!(matches!(
            registry.link(schema),
            Err(Error::ConflictingDeclaration(_))
        ));
    }
}

#[test]
/**
 * Verify exclusive declarations cannot be merged with either kind of declaration.
 */
fn exclusive_declarations_cannot_be_merged() {
    for shared in [false, true] {
        for reverse in [false, true] {
            let registry = Registry::new();
            let first = registry.authority();
            let second = registry.authority();
            let mut a = Component::default();
            let mut b = Component::default();
            a.declare(StateDefinition::new("/value", true));
            let definition = StateDefinition::new("/value", true);
            b.declare(if shared {
                definition.shared()
            } else {
                definition
            });
            let mut schema = StateSchema::default();
            if reverse {
                schema.add(&second, b);
                schema.add(&first, a);
            } else {
                schema.add(&first, a);
                schema.add(&second, b);
            }
            assert!(matches!(
                registry.link(schema),
                Err(Error::DuplicateExclusiveDeclaration(_))
            ));
        }
    }
}

#[test]
/**
 * Verify dependencies resolve regardless of provider order and require explicit grants.
 */
fn dependencies_link_in_either_order() {
    for reverse in [false, true] {
        let registry = Registry::new();
        let provider = registry.authority();
        let consumer = registry.authority();
        let mut a = Component::default();
        a.declare(
            StateDefinition::new("/feed", 10.0_f64)
                .allow_read(&consumer)
                .allow_write(&consumer),
        );
        let mut b = Component::default();
        b.require_read_write::<f64>("/feed");
        let mut schema = StateSchema::default();
        let consumer_id;
        if reverse {
            consumer_id = schema.add(&consumer, b);
            schema.add(&provider, a);
        } else {
            schema.add(&provider, a);
            consumer_id = schema.add(&consumer, b);
        }
        let linked = registry.link(schema).unwrap();
        let handle = linked
            .bindings(consumer_id)
            .unwrap()
            .read_write::<f64>("/feed")
            .unwrap();
        handle.write(15.0).unwrap();
        assert_eq!(handle.read().unwrap(), 15.0);
    }
}

#[test]
/**
 * Verify missing, mistyped, and unauthorized dependencies leave no partial registrations.
 */
fn failed_dependencies_are_atomic() {
    for case in 0..4 {
        for reverse in [false, true] {
            let registry = Registry::new();
            registry.register("/existing", 7_u32).unwrap();
            let provider = registry.authority();
            let consumer = registry.authority();
            let mut a = Component::default();
            a.declare(StateDefinition::new("/provided", 2_u32));
            let mut b = Component::default();
            match case {
                0 => b.require_read::<u32>("/missing"),
                1 => b.require_read::<bool>("/provided"),
                2 => b.require_read::<u32>("/provided"),
                3 => b.require_write::<u32>("/provided"),
                _ => unreachable!(),
            }
            let mut schema = StateSchema::default();
            if reverse {
                schema.add(&consumer, b);
                schema.add(&provider, a);
            } else {
                schema.add(&provider, a);
                schema.add(&consumer, b);
            }
            let error = registry.link(schema).err().expect("dependency must fail");
            match case {
                0 => assert!(matches!(error, Error::MissingDependency(_))),
                1 => assert!(matches!(error, Error::TypeMismatch(_))),
                _ => assert!(matches!(error, Error::AccessDenied(_))),
            }
            assert_eq!(registry.read("/existing").unwrap(), 7);
            assert!(matches!(
                registry.read("/provided"),
                Err(Error::MissingPath(_))
            ));
        }
    }
}

#[test]
/**
 * Verify providers also need declared access and bindings cannot elevate a requirement.
 */
fn declarations_do_not_grant_handles() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(StateDefinition::new("/value", 1_u32).allow_read(&owner));
    component.require_read::<u32>("/value");
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    assert_eq!(bindings.read::<u32>("/value").unwrap().read().unwrap(), 1);
    assert!(matches!(
        bindings.write::<u32>("/value"),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        bindings.read_write::<u32>("/value"),
        Err(Error::AccessDenied(_))
    ));
    assert!(matches!(
        bindings.read::<bool>("/value"),
        Err(Error::TypeMismatch(_))
    ));
}

#[test]
/**
 * Verify existing registrations are preserved when a schema collides with them.
 */
fn existing_paths_do_not_get_replaced_on_failure() {
    let registry = Registry::new();
    let existing = registry.register("/existing", 7_u32).unwrap();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(StateDefinition::new("/new", 1_u32));
    component.declare(StateDefinition::new("/existing", 99_u32));
    let mut schema = StateSchema::default();
    schema.add(&owner, component);
    assert!(matches!(
        registry.link(schema),
        Err(Error::DuplicatePath(_))
    ));
    assert_eq!(existing.read(&registry).unwrap(), 7);
    assert!(matches!(registry.read("/new"), Err(Error::MissingPath(_))));
}

#[derive(Clone, Debug, PartialEq)]
enum Mode {
    First,
    Second,
}

impl Serialize for Mode {
    /**
     * Deliberately encode both distinct typed values identically.
     */
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str("same")
    }
}

#[test]
/**
 * Verify defaults are compared as typed values even when their JSON is identical.
 */
fn shared_defaults_do_not_compare_only_serialized_json() {
    assert_eq!(
        serde_json::to_value(Mode::First).unwrap(),
        serde_json::to_value(Mode::Second).unwrap()
    );
    let registry = Registry::new();
    let first = registry.authority();
    let second = registry.authority();
    let mut a = Component::default();
    let mut b = Component::default();
    a.declare(StateDefinition::new("/mode", Mode::First).shared());
    b.declare(StateDefinition::new("/mode", Mode::Second).shared());
    let mut schema = StateSchema::default();
    schema.add(&first, a);
    schema.add(&second, b);
    assert!(matches!(
        registry.link(schema),
        Err(Error::ConflictingDeclaration(_))
    ));
}

#[test]
/**
 * Verify invalid defaults and invalid constraints cannot activate a schema.
 */
fn invalid_constraints_are_rejected() {
    for case in 0..4 {
        let registry = Registry::new();
        let owner = registry.authority();
        let mut component = Component::default();
        match case {
            0 => component.declare(StateDefinition::new("/value", 3.0_f64).range(0.0, 2.0)),
            1 => component.declare(StateDefinition::new("/value", 1.0_f64).range(2.0, 0.0)),
            2 => component.declare(StateDefinition::new("/value", 3_u32).allowed([1, 2])),
            3 => component.declare(StateDefinition::new("/value", f64::NAN)),
            _ => unreachable!(),
        }
        let mut schema = StateSchema::default();
        schema.add(&owner, component);
        assert!(registry.link(schema).is_err(), "case {case}");
        assert!(matches!(
            registry.read("/value"),
            Err(Error::MissingPath(_))
        ));
    }
}

#[test]
/**
 * Verify process inputs must start unavailable and typed enum values remain distinct.
 */
fn process_inputs_and_typed_values() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/mode", Mode::First)
            .allowed([Mode::First, Mode::Second])
            .allow_read(&owner)
            .allow_write(&owner),
    );
    component.require_read_write::<Mode>("/mode");
    component.declare(
        StateDefinition::<f64>::uninitialized("/input").lifetime(StateLifetime::ProcessInput),
    );
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let handle = linked
        .bindings(id)
        .unwrap()
        .read_write::<Mode>("/mode")
        .unwrap();
    handle.write(Mode::Second).unwrap();
    assert_eq!(handle.read().unwrap(), Mode::Second);
    assert!(matches!(
        registry.read("/input"),
        Err(Error::UninitializedValue(_))
    ));

    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    component
        .declare(StateDefinition::new("/input", 0.0_f64).lifetime(StateLifetime::ProcessInput));
    let mut schema = StateSchema::default();
    schema.add(&owner, component);
    assert!(registry.link(schema).is_err());
    assert!(matches!(
        registry.read("/input"),
        Err(Error::MissingPath(_))
    ));
}

#[test]
/**
 * Verify equivalent grants and allowed values are independent of insertion order.
 */
fn shared_sets_compare_without_order_or_duplicates() {
    let registry = Registry::new();
    let first = registry.authority();
    let second = registry.authority();
    let mut a = Component::default();
    a.declare(
        StateDefinition::new("/mode", Mode::First)
            .shared()
            .allowed([Mode::First, Mode::Second])
            .allow_read(&first)
            .allow_read(&second),
    );
    a.require_read::<Mode>("/mode");
    let mut b = Component::default();
    b.declare(
        StateDefinition::new("/mode", Mode::First)
            .shared()
            .allowed([Mode::Second, Mode::First, Mode::Second])
            .allow_read(&second)
            .allow_read(&first),
    );
    b.require_read::<Mode>("/mode");
    let mut schema = StateSchema::default();
    let a = schema.add(&first, a);
    let b = schema.add(&second, b);
    let linked = registry.link(schema).unwrap();
    assert_eq!(
        linked
            .bindings(a)
            .unwrap()
            .read::<Mode>("/mode")
            .unwrap()
            .read()
            .unwrap(),
        Mode::First
    );
    assert_eq!(
        linked
            .bindings(b)
            .unwrap()
            .read::<Mode>("/mode")
            .unwrap()
            .read()
            .unwrap(),
        Mode::First
    );
}

#[test]
/**
 * Verify foreign grants cannot authorize a component in this registry.
 */
fn foreign_grants_are_rejected_without_registration() {
    let registry = Registry::new();
    let foreign = Registry::new();
    let owner = registry.authority();
    let foreign_authority = foreign.authority();
    let mut component = Component::default();
    component.declare(StateDefinition::new("/value", 1_u32).allow_read(&foreign_authority));
    let mut schema = StateSchema::default();
    schema.add(&owner, component);
    assert!(matches!(registry.link(schema), Err(Error::ForeignHandle)));
    assert!(matches!(
        registry.read("/value"),
        Err(Error::MissingPath(_))
    ));
}

#[test]
/**
 * Verify a leaf and branch conflict cannot partially install other declarations.
 */
fn existing_branch_conflicts_are_atomic() {
    let registry = Registry::new();
    let existing = registry.register("/machine/value", 7_u32).unwrap();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(StateDefinition::new("/other", 1_u32));
    component.declare(StateDefinition::new("/machine", 2_u32));
    let mut schema = StateSchema::default();
    schema.add(&owner, component);
    assert!(matches!(registry.link(schema), Err(Error::PathConflict(_))));
    assert_eq!(existing.read(&registry).unwrap(), 7);
    assert!(matches!(
        registry.read("/other"),
        Err(Error::MissingPath(_))
    ));
}

/**
 * Reject a conflicting branch and preserve the original root and observer cursor.
 */
#[test]
fn branch_conflicts_never_partial_install() {
    let registry = Registry::new();
    let observer = registry.observer();
    observer.observe(&["/".to_owned()]).unwrap();
    for paths in [["/a", "/a/b"], ["/a/b", "/a"], ["/ok", "/bad.name"]] {
        let mut component = Component::default();
        for path in paths {
            component.declare(StateDefinition::new(path, true));
        }
        let mut schema = StateSchema::default();
        schema.add(&registry.authority(), component);
        assert!(matches!(
            registry.link(schema),
            Err(Error::PathConflict(_) | Error::InvalidPath(_))
        ));
        assert_eq!(registry.read("/").unwrap(), serde_json::json!({}));
        assert_eq!(observer.poll().unwrap(), Default::default());
    }
}

/**
 * Racing installers contend on the existing store. Only the winner's
 * private leaf may appear alongside the contested registration.
 */
#[test]
fn conflicting_concurrent_links_never_merge() {
    let registry = Registry::new();
    let gate = std::sync::Arc::new(std::sync::Barrier::new(2));
    let workers = ["/left", "/right"].map(|path| {
        let registry = registry.clone();
        let gate = gate.clone();
        std::thread::spawn(move || {
            let mut component = Component::default();
            component.declare(StateDefinition::new(path, true));
            component.declare(StateDefinition::new("/winner", path));
            let mut schema = StateSchema::default();
            schema.add(&registry.authority(), component);
            gate.wait();
            (path, registry.link(schema))
        })
    });
    let mut successes = 0;
    for worker in workers {
        let (path, result) = worker.join().unwrap();
        match result {
            Ok(_) => {
                successes += 1;
                assert_eq!(registry.read("/winner").unwrap(), path);
                assert_eq!(registry.read(path).unwrap(), true);
            }
            Err(Error::DuplicatePath(_)) => {
                assert!(matches!(registry.read(path), Err(Error::MissingPath(_))))
            }
            Err(other) => panic!("{other}"),
        }
    }
    assert_eq!(successes, 1);
}
