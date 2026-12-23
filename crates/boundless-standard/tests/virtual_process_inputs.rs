//! Process input sampling and fault behavior of the virtual bus.

use boundless_sdk::hal::{Axis, Bus, DriveFault, Feedback, ProcessInputs, Setpoint};
use boundless_standard::VirtualBus;
use std::time::Duration;

/// Produce changing channels, including a deliberately stale tag on odd exchanges.
fn sample(exchange: u64) -> ProcessInputs {
    let mut inputs = ProcessInputs::new(exchange.saturating_sub(exchange % 2));
    inputs.numeric[2] = Some(exchange as f64 * -0.5);
    inputs.digital[15] = Some(exchange.is_multiple_of(2));
    inputs
}

/// Detect any sampling attempt after a failed exchange.
fn unexpected_sample(_: u64) -> ProcessInputs {
    panic!("inputs must not be sampled after a failed exchange")
}

/// Initialize one virtual axis for an exchange test.
fn initialize(bus: &mut VirtualBus, feedback: &mut [Feedback; 1]) {
    bus.initialize(
        &[Axis {
            id: "X".into(),
            initial: 1.,
        }],
        Duration::from_millis(1),
        feedback,
    )
    .unwrap();
}

/// Preserve callback values and tags while exchanging commands exactly once.
#[test]
fn changing_inputs_follow_requested_exchange() {
    let mut bus = VirtualBus::default().with_process_inputs(sample);
    let mut feedback = [Feedback::default()];
    initialize(&mut bus, &mut feedback);
    for exchange in 1..=4 {
        let command = Setpoint {
            position: exchange as f64,
            velocity: -2.,
        };
        let inputs = bus
            .cycle_with_inputs(&[command], &mut feedback, exchange)
            .unwrap();
        assert_eq!(inputs, sample(exchange));
        assert_eq!(feedback[0].position, command.position);
        assert_eq!(feedback[0].velocity, command.velocity);
    }
    bus.shutdown();
}

/// The default bus returns empty tagged inputs and still supports legacy cycles.
#[test]
fn default_inputs_and_legacy_cycles() {
    let mut bus = VirtualBus::default();
    let mut feedback = [Feedback::default()];
    initialize(&mut bus, &mut feedback);
    let command = Setpoint {
        position: 5.,
        velocity: 1.,
    };
    assert_eq!(
        bus.cycle_with_inputs(&[command], &mut feedback, 77),
        Ok(ProcessInputs::new(77))
    );
    assert_eq!(feedback[0].position, 5.);
    bus.cycle(&[Setpoint::default()], &mut feedback).unwrap();
    assert_eq!(feedback[0].position, 0.);
    bus.shutdown();
}

/// Failures propagate without invoking the input function or consuming extra cycles.
#[test]
fn faults_and_legacy_cycles_do_not_sample_inputs() {
    let mut bus = VirtualBus::with_fault(2, 0).with_process_inputs(unexpected_sample);
    let mut feedback = [Feedback::default()];
    initialize(&mut bus, &mut feedback);
    let commands = [Setpoint {
        position: 2.,
        velocity: 1.,
    }];
    assert_eq!(
        bus.cycle_with_inputs(&[], &mut feedback, 1),
        Err(DriveFault::Batch)
    );
    bus.cycle(&commands, &mut feedback).unwrap();
    assert_eq!(
        bus.cycle_with_inputs(&commands, &mut feedback, 2),
        Err(DriveFault::Axis(0))
    );
    bus.shutdown();

    let mut bus = VirtualBus::with_fault(2, 0).with_process_inputs(sample);
    initialize(&mut bus, &mut feedback);
    bus.cycle_with_inputs(&commands, &mut feedback, 10).unwrap();
    assert_eq!(
        bus.cycle_with_inputs(&commands, &mut feedback, 11),
        Err(DriveFault::Axis(0))
    );
    bus.shutdown();
}
