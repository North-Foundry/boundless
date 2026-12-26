//! Step through the worker and actor boundaries without scheduler timing.
use super::*;
use boundless_hal::{ProcessLayout, ProcessOutputs};
use boundless_sdk::process::ProcessMapping;
use boundless_sim::VirtualBus;
use boundless_state::{Registry, StateSchema};

/**
 * Exercise repeated values, skipped requests, failed transfers and feedback
 * quality using a single recycled frame.
 */
#[test]
fn transmission_matches_only_the_confirmed_snapshot() {
    let registry = Registry::new();
    let owner = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/request", false)
            .lifetime(StateLifetime::Runtime)
            .external_access(Access::ReadOnly)
            .allow_read(&owner)
            .allow_write(&owner),
    );
    component.require_read_write::<bool>("/request");
    component.declare(
        StateDefinition::<f64>::uninitialized("/feedback")
            .range(0., 1.)
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::ReadWrite)
            .allow_write(&owner),
    );
    component.require_write::<f64>("/feedback");
    let mut schema = StateSchema::default();
    let id = schema.add(&owner, component);
    let linked = registry.link(schema).unwrap();
    let bindings = linked.bindings(id).unwrap();
    let request = bindings.write::<bool>("/request").unwrap();
    let write = || {
        let mut transaction = bindings.transaction();
        transaction.set(&request, true).unwrap();
        transaction.commit_versioned().unwrap()
    };
    let mut channels = ProcessLayout::builder();
    let output = channels.output::<bool>("request").unwrap();
    let input = channels.input::<f64>("feedback").unwrap();
    let layout = channels.build().unwrap();
    let mut outputs = ProcessOutputs::new(layout.layout().outputs).unwrap();
    let bus = VirtualBus::default().with_channels(layout);
    let mapping = ProcessMapping::builder(registry, bindings.clone())
        .input("/feedback", input)
        .output("/request", output)
        .build()
        .unwrap();
    let (_, publisher, mut worker) = resolve(mapping, &bus).unwrap();
    assert!(publisher.check_input("/feedback").is_err());
    assert!(publisher.check_input("/ordinary").is_ok());
    let first = write();
    assert!(publisher.transmitted("/ordinary", first).is_err());
    worker.prepare(&mut outputs, 1);
    assert!(!output.get(&outputs).unwrap());
    worker.confirm(1);
    let mut frame = worker.take(None).unwrap();
    frame.inputs[0] = Sample::Stale;
    publisher.observe(frame).unwrap();
    assert!(publisher.check_input("/feedback").is_err());
    assert_eq!(publisher.transmitted("/request", first), Ok(false));

    let skipped = write();
    let latest = write();
    worker.prepare(&mut outputs, 2);
    assert!(output.get(&outputs).unwrap());
    worker.confirm(2);
    let mut frame = worker.take(None).unwrap();
    frame.inputs[0] = Sample::Value(ProcessValue::Numeric(2.));
    publisher.observe(frame).unwrap();
    assert!(publisher.check_input("/feedback").is_err());
    assert_eq!(publisher.transmitted("/request", first), Ok(true));
    assert_eq!(publisher.transmitted("/request", latest), Ok(false));

    worker.prepare(&mut outputs, 3);
    publisher.observe(worker.take(None).unwrap()).unwrap();
    assert!(publisher.transmitted("/request", skipped).is_err());
    assert_eq!(publisher.transmitted("/request", latest), Ok(false));
    worker.prepare(&mut outputs, 4);
    worker.confirm(4);
    let mut frame = worker.take(None).unwrap();
    frame.inputs[0] = Sample::Value(ProcessValue::Numeric(0.5));
    publisher.observe(frame).unwrap();
    assert!(publisher.check_input("/feedback").is_ok());
    assert_eq!(publisher.transmitted("/request", latest), Ok(true));
    assert!(publisher.transmitted("/request", first).is_err());
    publisher.invalidate().unwrap();
    assert!(publisher.check_input("/feedback").is_err());
}
