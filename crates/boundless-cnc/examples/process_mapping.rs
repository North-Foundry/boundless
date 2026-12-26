//! Map generic application state to typed process channels.

use boundless_cnc::{Axis, Configuration, Controller, Execution, Limits, MotionConfig};
use boundless_sdk::{
    hal::ProcessLayout,
    process::ProcessMapping,
    state::{Access, Component, Registry, StateDefinition, StateLifetime, StateSchema},
};
use boundless_sim::VirtualBus;
use std::time::Duration;

/**
 * Configure a sensor and a requested output on a virtual bus.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut channels = ProcessLayout::builder();
    let sensor = channels.input::<f64>("sensor")?;
    let setpoint = channels.output::<f64>("setpoint")?;
    let code = channels.output::<i64>("execution")?;
    let layout = channels.build()?;

    let registry = Registry::new();
    let authority = registry.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::<f64>::uninitialized("/sensor")
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::ReadWrite)
            .allow_write(&authority),
    );
    component.require_write::<f64>("/sensor");
    component.declare(
        StateDefinition::new("/set", 1_f64)
            .lifetime(StateLifetime::Configuration)
            .external_access(Access::ReadOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    component.require_read_write::<f64>("/set");
    Execution::declare_code(&mut component, &authority);
    let mut schema = StateSchema::default();
    let id = schema.add(&authority, component);
    let linked = registry.link(schema)?;
    let mapping = ProcessMapping::builder(registry, linked.bindings(id)?.clone())
        .input("/sensor", sensor)
        .output("/set", setpoint)
        .output("/cnc/execution_code", code)
        .build()?;
    let machine = Configuration {
        id: "mapping-example".into(),
        axes: vec![Axis {
            id: "X".into(),
            initial: 0.,
        }],
        limits: Limits {
            velocity: 10.,
            acceleration: 100.,
            jerk: 1000.,
            cycle: Duration::from_millis(1),
        },
    };
    let cnc = Controller::builder(
        machine,
        VirtualBus::default().with_channels(layout),
        MotionConfig::Reactive { axis: 0 },
    )
    .process_mapping(mapping)
    .build()?;
    cnc.start()?;
    cnc.stop()?;
    cnc.try_shutdown()?;
    Ok(())
}
