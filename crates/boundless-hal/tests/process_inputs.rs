//! Typed process images and object-safe exchange.

use boundless_hal::{Axis, Bus, DriveFault, Feedback, ProcessInputs, Setpoint};
use std::time::Duration;

#[derive(Default)]
struct CountingBus {
    calls: usize,
    fail: bool,
}

impl Bus for CountingBus {
    /// Accept initialization for this contract test.
    fn initialize(
        &mut self,
        _: &[Axis],
        _: Duration,
        _: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        Ok(())
    }

    /// Count calls and optionally return a drive fault.
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        _: &boundless_hal::ProcessOutputs,
        feedback: &mut [Feedback],
        _: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.calls += 1;
        if self.fail {
            return Err(DriveFault::Axis(0));
        }
        feedback[0].position = commands[0].position;
        Ok(())
    }

    /// No outputs are owned by this test double.
    fn shutdown(&mut self) {}
}

use boundless_hal::{Channels, ProcessOutputs, Sample};

/**
 * Clear all slots between acquisitions and reject invalid outputs atomically.
 */
#[test]
fn freshness_and_validation() {
    let shape = Channels {
        numeric: 10,
        digital: 20,
        integer: 1,
    };
    let mut inputs = ProcessInputs::new(shape).unwrap();
    inputs.begin(42);
    inputs.set_numeric(9, Sample::tagged(41, 42, 3.)).unwrap();
    assert_eq!(inputs.numeric(9), Ok(Sample::Stale));
    inputs.set_numeric(8, Sample::Value(f64::NAN)).unwrap();
    assert_eq!(inputs.numeric(8), Ok(Sample::Invalid));
    inputs.set_integer(0, Sample::Value(i64::MAX)).unwrap();
    inputs.set_digital(19, Sample::Value(true)).unwrap();
    assert_eq!(inputs.integer(0), Ok(Sample::Value(i64::MAX)));
    inputs.begin(43);
    assert_eq!(inputs.exchange(), 43);
    assert_eq!(inputs.numeric(9), Ok(Sample::Missing));
    assert_eq!(inputs.integer(0), Ok(Sample::Missing));
    assert_eq!(inputs.digital(19), Ok(Sample::Missing));
    assert_eq!(inputs.integer(1), Err(DriveFault::Batch));
    let mut outputs = ProcessOutputs::new(shape).unwrap();
    outputs.set_numeric(1, 2.).unwrap();
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(outputs.set_numeric(1, invalid), Err(DriveFault::Batch));
        assert_eq!(outputs.numeric(1), Ok(2.));
    }
    for numeric in [usize::MAX, 1 << 21] {
        assert_eq!(
            ProcessInputs::new(Channels { numeric, ..shape }),
            Err(DriveFault::Configuration)
        );
    }
}

/**
 * Empty layouts still exchange exactly once and propagate adapter failure.
 */
#[test]
fn single_exchange() {
    let mut bus = CountingBus::default();
    let mut feedback = [Feedback::default()];
    let commands = [Setpoint {
        position: 3.,
        velocity: 2.,
    }];
    let mut inputs = ProcessInputs::default();
    let outputs = ProcessOutputs::default();
    let interface: &mut dyn Bus = &mut bus;
    inputs.begin(42);
    interface
        .exchange(&commands, &outputs, &mut feedback, &mut inputs)
        .unwrap();
    assert_eq!(feedback[0].position, 3.);
    assert_eq!(bus.calls, 1);
    bus.fail = true;
    inputs.begin(43);
    assert_eq!(
        bus.exchange(&commands, &outputs, &mut feedback, &mut inputs),
        Err(DriveFault::Axis(0))
    );
    assert_eq!(bus.calls, 2);
}
