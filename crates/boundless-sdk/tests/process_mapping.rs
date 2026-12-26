use boundless_sdk::hal::{DriveFault, ProcessLayout};
use boundless_sdk::process::{Association, ProcessMapping};
use boundless_sdk::state::{Bindings, Component, Registry, StateDefinition, StateSchema};

/**
 * Link a component with access to the test state.
 */
fn state() -> (Registry, Bindings) {
    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/set", 1.0_f64)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    component.require_read_write::<f64>("/set");
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap().clone();
    (registry, bindings)
}

/**
 * Transfer the supplied registry and ordered associations, including output fanout.
 */
#[test]
fn mapping_parts() {
    let (registry, bindings) = state();
    let mut layout = ProcessLayout::builder();
    let sensor = layout.input::<f64>("sensor").unwrap();
    let set = layout.output::<f64>("set").unwrap();
    let mirror = layout.output::<f64>("mirror").unwrap();
    let mode = layout.output::<i64>("mode").unwrap();
    let enabled = layout.input::<bool>("enabled").unwrap();
    let count = layout.input::<i64>("count").unwrap();
    let flag = layout.output::<bool>("flag").unwrap();
    let mapping = ProcessMapping::builder(registry, bindings)
        .input("/sensor", sensor)
        .output("/set", set)
        .output("/set", mirror)
        .output("/mode", mode)
        .input("/enabled", enabled)
        .input("/count", count)
        .output("/flag", flag)
        .build()
        .unwrap();
    let (registry, bindings, associations) = mapping.into_parts();
    assert_eq!(registry.read("/set").unwrap().as_f64(), Some(1.0));
    assert_eq!(bindings.read::<f64>("/set").unwrap().read().unwrap(), 1.0);
    assert!(
        matches!(associations[0], Association::InputNumeric(ref path, handle) if path == "/sensor" && handle == sensor)
    );
    assert!(matches!(associations[1], Association::OutputNumeric(_, handle) if handle == set));
    assert!(matches!(associations[2], Association::OutputNumeric(_, handle) if handle == mirror));
    assert!(matches!(associations[3], Association::OutputInteger(..)));
    assert!(matches!(associations[4], Association::InputDigital(..)));
    assert!(matches!(associations[5], Association::InputInteger(..)));
    assert!(matches!(associations[6], Association::OutputDigital(..)));
}

/**
 * Reject conflicting slots and input paths, mixed owners and empty mappings.
 */
#[test]
fn invalid_mappings() {
    let mut layout = ProcessLayout::builder();
    let input = layout.input::<f64>("input").unwrap();
    let second = layout.input::<bool>("second").unwrap();
    let output = layout.output::<i64>("output").unwrap();
    let mut foreign = ProcessLayout::builder();
    let foreign_output = foreign.output::<i64>("output").unwrap();
    let (registry, bindings) = state();
    assert!(matches!(
        ProcessMapping::builder(registry.clone(), bindings.clone()).build(),
        Err(DriveFault::Configuration)
    ));
    assert!(matches!(
        ProcessMapping::builder(registry.clone(), bindings.clone())
            .input("/same", input)
            .input("/same", second)
            .build(),
        Err(DriveFault::Configuration)
    ));
    assert!(matches!(
        ProcessMapping::builder(registry.clone(), bindings.clone())
            .input("/one", input)
            .input("/two", input)
            .build(),
        Err(DriveFault::Configuration)
    ));
    assert!(matches!(
        ProcessMapping::builder(registry.clone(), bindings.clone())
            .output("/one", output)
            .output("/two", output)
            .build(),
        Err(DriveFault::Configuration)
    ));
    assert!(matches!(
        ProcessMapping::builder(registry, bindings)
            .input("/one", input)
            .output("/two", foreign_output)
            .build(),
        Err(DriveFault::Configuration)
    ));
}
