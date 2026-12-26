//! Configure a virtual EDM device and its external control.
use boundless_hal::{ProcessLayout, Sample};
use boundless_sim::{
    VirtualBus,
    edm::{EdmScenarioStep, EdmSimulator},
};

/**
 * Build a validated virtual device and configure manual signals.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut builder = ProcessLayout::builder();
    let demand = builder.input::<f64>("edm.demand")?;
    let ready = builder.input::<bool>("edm.ready")?;
    let enabled = builder.output::<bool>("edm.enabled")?;
    let layout = builder.build()?;
    let edm = EdmSimulator::builder()
        .demand_output(demand)
        .ready_output(ready)
        .enabled_input(enabled)
        .build()?;
    let control = edm.control();
    let _bus = edm.attach(VirtualBus::default().with_channels(layout.clone()))?;
    control.set_demand(0.65)?;
    control.set_ready(true);
    let automatic = EdmSimulator::builder()
        .demand_output(demand)
        .ready_output(ready)
        .scenario(vec![
            EdmScenarioStep {
                cycles: 500,
                demand: Sample::Value(1.),
                ready: true,
            },
            EdmScenarioStep {
                cycles: 200,
                demand: Sample::Value(-0.8),
                ready: true,
            },
            EdmScenarioStep {
                cycles: 300,
                demand: Sample::Value(0.),
                ready: false,
            },
            EdmScenarioStep {
                cycles: 500,
                demand: Sample::Value(0.5),
                ready: true,
            },
        ])
        .build()?;
    let _automatic_bus = automatic.attach(VirtualBus::default().with_channels(layout))?;
    Ok(())
}
