//! Step through the worker and actor boundaries without scheduler timing.
use super::*;
use boundless_hal::{ProcessLayout, ProcessOutputs};
use boundless_sdk::process::ProcessMapping;
use boundless_sim::VirtualBus;
use boundless_state::{Registry, StateSchema};

/**
 * Advance a logical bus clock by hand. No actor, elapsed-time assumption
 * or telemetry report participates in admission or acknowledgement.
 */
#[test]
fn transmission_matches_only_the_confirmed_snapshot() {
    for period_us in [250, 500, 1000, 2000, 4000] {
        step_exchanges(period_us);
    }
}

fn step_exchanges(period_us: u64) {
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
        transaction.commit_versioned()
    };
    let mut channels = ProcessLayout::builder();
    let output = channels.output::<bool>("request").unwrap();
    let mirror = channels.output::<bool>("mirror").unwrap();
    let input = channels.input::<f64>("feedback").unwrap();
    let layout = channels.build().unwrap();
    let mut outputs = ProcessOutputs::new(layout.layout().outputs).unwrap();
    let mut image = boundless_hal::ProcessInputs::new(layout.layout().inputs).unwrap();
    let bus = VirtualBus::default().with_channels(layout);
    let mapping = ProcessMapping::builder(registry, bindings.clone())
        .input("/feedback", input)
        .output("/request", output)
        .output("/request", mirror)
        .build()
        .unwrap();
    let (_, publisher, mut worker) = resolve(mapping, &bus).unwrap();
    assert!(publisher.check_input("/feedback").is_err());
    assert!(publisher.check_input("/ordinary").is_ok());
    let mut clock = 0;
    let mut tick = || {
        clock += period_us;
        clock / period_us
    };
    worker.prepare(&mut outputs, tick());
    let first = write().unwrap(); // After the first cutoff.
    assert!(publisher.transmitted("/ordinary", first).is_err());
    assert!(!output.get(&outputs).unwrap());
    worker.confirm(1);
    assert_eq!(publisher.transmitted("/request", first), Ok(false));
    image.begin(1);
    image.set_numeric(0, Sample::Stale).unwrap();
    worker.observe(&image);
    publisher
        .observe(&mut worker.mailbox.swap(worker.current.clone()))
        .unwrap();
    assert_eq!(
        publisher.check_input("/feedback"),
        Err("stale process input")
    );

    for _ in 0..1024 {
        assert!(matches!(write(), Err(boundless_state::Error::OutputBusy)));
    }
    worker.prepare(&mut outputs, tick());
    assert!(output.get(&outputs).unwrap() && mirror.get(&outputs).unwrap());
    assert_eq!(worker.current.versions, [first, first]);
    assert_eq!(publisher.transmitted("/request", first), Ok(false));
    worker.confirm(2);
    assert_eq!(publisher.transmitted("/request", first), Ok(true));
    let second = write().unwrap(); // Identical value before the third cutoff.
    assert!(second > first);
    assert_eq!(publisher.transmitted("/request", second), Ok(false));
    image.begin(2);
    image.set_numeric(0, Sample::Value(2.)).unwrap();
    worker.observe(&image);
    publisher
        .observe(&mut worker.mailbox.swap(worker.current.clone()))
        .unwrap();
    assert_eq!(
        publisher.check_input("/feedback"),
        Err("invalid process input")
    );
    worker.prepare(&mut outputs, tick());
    assert_eq!(worker.current.versions, [second, second]);
    worker.confirm(3);
    assert_eq!(publisher.transmitted("/request", second), Ok(true));

    // Hold one observation while the worker keeps cycling and acknowledging.
    image.begin(3);
    worker.observe(&image);
    let mut held = worker.mailbox.swap(worker.current.clone());
    for _ in 0..100 {
        let n = tick();
        worker.prepare(&mut outputs, n);
        worker.confirm(n);
        image.begin(n);
        image.set_numeric(0, Sample::Value(0.5)).unwrap();
        worker.observe(&image);
    }
    publisher.observe(&mut held).unwrap();
    publisher
        .observe(&mut worker.mailbox.swap(worker.current.clone()))
        .unwrap();
    assert_eq!(publisher.status().unwrap().transmitted_at, Some(103));
    assert!(publisher.check_input("/feedback").is_ok());
    let failed = write().unwrap();
    worker.prepare(&mut outputs, tick());
    publisher.observe(&mut worker.finish()).unwrap();
    assert!(publisher.transmitted("/request", failed).is_err());
    assert!(matches!(write(), Err(boundless_state::Error::OutputClosed)));
    assert_eq!(publisher.status().unwrap().transmitted_at, Some(103));
    publisher.invalidate().unwrap();
    assert_eq!(
        publisher.check_input("/feedback"),
        Err("missing process input")
    );
}
