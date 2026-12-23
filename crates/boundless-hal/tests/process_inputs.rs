//! Contract tests for the default process input exchange.

use boundless_hal::{Axis, Bus, DriveFault, Feedback, ProcessInputs, Setpoint};
use std::time::Duration;

#[derive(Default)]
struct LegacyBus {
    calls: usize,
    fail: bool,
}

impl Bus for LegacyBus {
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
    fn cycle(
        &mut self,
        commands: &[Setpoint],
        feedback: &mut [Feedback],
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

/// Empty samples retain the supplied tag and expose all channels as missing.
#[test]
fn empty_sample() {
    assert_eq!(ProcessInputs::NUMERIC_COUNT, 8);
    let inputs = ProcessInputs::new(u64::MAX);
    assert_eq!(inputs.exchange, u64::MAX);
    assert_eq!(inputs.numeric, [None; 8]);
    assert_eq!(inputs.digital, [None; 16]);
    assert_eq!(ProcessInputs::default(), ProcessInputs::new(0));
}

/// Legacy adapters exchange exactly once and propagate errors through the default method.
#[test]
fn default_exchange_calls_cycle_once() {
    let mut bus = LegacyBus::default();
    let mut feedback = [Feedback::default()];
    let commands = [Setpoint {
        position: 3.,
        velocity: 2.,
    }];
    let interface: &mut dyn Bus = &mut bus;
    assert_eq!(
        interface.cycle_with_inputs(&commands, &mut feedback, 42),
        Ok(ProcessInputs::new(42))
    );
    assert_eq!(bus.calls, 1);
    assert_eq!(feedback[0].position, 3.);
    bus.fail = true;
    assert_eq!(
        bus.cycle_with_inputs(&commands, &mut feedback, 43),
        Err(DriveFault::Axis(0))
    );
    assert_eq!(bus.calls, 2);
}
