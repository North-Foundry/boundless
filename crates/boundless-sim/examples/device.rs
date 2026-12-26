//! A device that echoes a process output into a sensor input.
use boundless_hal::{
    Axis, Bus, Channels, Feedback, ProcessInputs, ProcessLayout, ProcessOutputs, Sample, Setpoint,
};
use boundless_sim::VirtualBus;
use std::time::Duration;

/**
 * Echo a floating-point command through an ideal device.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let channels = Channels {
        numeric: 1,
        ..Channels::default()
    };
    let mut bus = VirtualBus::default()
        .with_layout(ProcessLayout {
            inputs: channels,
            outputs: channels,
        })
        .with_device(|outputs, inputs| inputs.set_numeric(0, Sample::Value(outputs.numeric(0)?)));
    let mut feedback = [Feedback::default()];
    bus.initialize(
        &[Axis {
            id: "X".into(),
            initial: 0.,
        }],
        Duration::from_millis(1),
        &mut feedback,
    )?;
    let mut outputs = ProcessOutputs::new(channels)?;
    let mut inputs = ProcessInputs::new(channels)?;
    outputs.set_numeric(0, 0.5)?;
    inputs.begin(1);
    let result = bus.exchange(&[Setpoint::default()], &outputs, &mut feedback, &mut inputs);
    bus.shutdown();
    result?;
    println!("{:?}", inputs.numeric(0)?);
    Ok(())
}
