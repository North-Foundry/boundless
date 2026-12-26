//! Exercise configured process outputs through the controller lifecycle.

use boundless_cnc::{
    Axis, Bus, Channels, Configuration, Controller, DriveFault, Feedback, Limits, MotionConfig,
    ProcessInputs, ProcessLayout, ProcessOutputs, Setpoint, StartInputs,
};
use boundless_sdk::hal::Sample;
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    },
    time::{Duration, Instant},
};

#[derive(Default)]
struct Observations {
    exchanges: AtomicU64,
    shutdowns: AtomicUsize,
    fail: AtomicBool,
    invalid: AtomicBool,
}

struct ObservedBus {
    inner: VirtualBus,
    observations: Arc<Observations>,
}

impl Bus for ObservedBus {
    fn layout(&self) -> ProcessLayout {
        self.inner.layout()
    }

    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, cycle, feedback)
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        if self.observations.fail.load(Ordering::Acquire) {
            return Err(DriveFault::Axis(0));
        }
        let result = self.inner.exchange(commands, outputs, feedback, inputs);
        self.observations.exchanges.fetch_add(1, Ordering::Release);
        result
    }

    fn shutdown(&mut self) {
        self.inner.shutdown();
        self.observations.shutdowns.fetch_add(1, Ordering::Release);
    }
}

fn configuration() -> Configuration {
    Configuration {
        id: "output-lifecycle".into(),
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
    }
}

fn layout() -> ProcessLayout {
    let channels = Channels {
        numeric: 1,
        integer: 1,
        digital: 1,
    };
    ProcessLayout {
        inputs: channels,
        outputs: channels,
    }
}

fn wait_for_exchanges(observations: &Observations) {
    let target = observations.exchanges.load(Ordering::Acquire) + 3;
    let deadline = Instant::now() + Duration::from_secs(5);
    while observations.exchanges.load(Ordering::Acquire) < target {
        assert!(Instant::now() < deadline, "exchange did not advance");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn configured_outputs_survive_pause_resume_stop_and_fault() {
    let observations = Arc::new(Observations::default());
    let device_observations = Arc::clone(&observations);
    let bus = ObservedBus {
        inner: VirtualBus::default()
            .with_layout(layout())
            .with_device(move |outputs, inputs| {
                let numeric = outputs.numeric(0)?;
                let integer = outputs.integer(0)?;
                let digital = outputs.digital(0)?;
                if numeric != 0.75 || integer != -7 || !digital {
                    device_observations.invalid.store(true, Ordering::Release);
                }
                inputs.set_numeric(0, Sample::Value(numeric))?;
                inputs.set_integer(0, Sample::Value(integer))?;
                inputs.set_digital(0, Sample::Value(digital))
            }),
        observations: Arc::clone(&observations),
    };
    let mut outputs = ProcessOutputs::new(layout().outputs).unwrap();
    outputs.set_numeric(0, 0.75).unwrap();
    outputs.set_integer(0, -7).unwrap();
    outputs.set_digital(0, true).unwrap();
    let cnc = Controller::builder(configuration(), bus, MotionConfig::Reactive { axis: 0 })
        .process_outputs(outputs)
        .build()
        .unwrap();

    wait_for_exchanges(&observations);
    cnc.start_with(StartInputs::reactive_velocity(1.)).unwrap();
    wait_for_exchanges(&observations);
    cnc.pause().unwrap();
    wait_for_exchanges(&observations);
    cnc.resume().unwrap();
    wait_for_exchanges(&observations);
    cnc.stop().unwrap();
    wait_for_exchanges(&observations);
    observations.fail.store(true, Ordering::Release);
    let deadline = Instant::now() + Duration::from_secs(5);
    while observations.shutdowns.load(Ordering::Acquire) == 0 {
        assert!(Instant::now() < deadline, "fault did not shut down the bus");
        std::thread::sleep(Duration::from_millis(1));
    }
    cnc.shutdown();
    assert_eq!(observations.shutdowns.load(Ordering::Acquire), 1);
    assert!(!observations.invalid.load(Ordering::Acquire));
}

#[test]
fn mismatched_output_layout_is_rejected_before_exchange() {
    let bus = VirtualBus::default().with_layout(layout());
    let result = Controller::builder(configuration(), bus, MotionConfig::Reactive { axis: 0 })
        .process_outputs(ProcessOutputs::default())
        .build();
    assert!(result.is_err());
}
