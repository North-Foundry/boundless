//! Exercise exchange-tagged process velocity through the real cyclic worker.

use boundless_cnc::{
    Axis, Bus, Configuration, Controller, DriveFault, Error, Feedback, Limits, MotionConfig,
    ProcessInputs, Setpoint, StartInputs,
};
use boundless_sim::VirtualBus;
use crossbeam_channel::{Receiver, Sender, bounded};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};

const WINDOW: usize = 16;

/**
 * Alternate direction and interleave every unavailable or invalid case
 * with a moving request. A second channel must never drive this axis.
 */
fn script(
    _: &boundless_sdk::hal::ProcessOutputs,
    inputs: &mut ProcessInputs,
) -> Result<(), DriveFault> {
    use boundless_sdk::hal::Sample;
    inputs.set_digital(2, Sample::Value(true))?;
    inputs.set_numeric(1, Sample::Value(9.))?;
    let value = match inputs.exchange() % 16 {
        1 | 15 => Sample::Value(-2.),
        3 => Sample::Missing,
        5 => Sample::Stale,
        7 => Sample::Value(f64::NAN),
        9 => Sample::Value(f64::INFINITY),
        11 => Sample::Value(f64::NEG_INFINITY),
        13 => Sample::Value(0.),
        _ => Sample::Value(2.),
    };
    inputs.set_numeric(2, value)
}

type Exchange = (u64, [Setpoint; 2]);

struct RecordingBus {
    inner: VirtualBus,
    capture: Arc<AtomicBool>,
    remaining: usize,
    send: Sender<Exchange>,
}

impl Bus for RecordingBus {
    /**
     * Initialize stationary drives once.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        period: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, period, feedback)
    }

    fn layout(&self) -> boundless_sdk::hal::ProcessLayout {
        self.inner.layout()
    }

    /// Record a bounded window without parking the cyclic worker.
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        let exchange = inputs.exchange();
        if self.capture.swap(false, Ordering::AcqRel) {
            self.remaining = WINDOW;
        }
        if self.remaining > 0 {
            self.remaining -= 1;
            self.send
                .try_send((exchange, commands.try_into().unwrap()))
                .unwrap();
        }
        Ok(())
    }

    /**
     * Disable the simulated drives.
     */
    fn shutdown(&mut self) {
        self.inner.shutdown();
    }
}

struct Fixture {
    cnc: Controller,
    capture: Arc<AtomicBool>,
    receive: Receiver<Exchange>,
}

impl Fixture {
    /**
     * Run a real worker using numerical channel two.
     */
    fn new(process: bool) -> Self {
        let capture = Arc::new(AtomicBool::new(false));
        let (send, receive) = bounded(WINDOW);
        let bus = RecordingBus {
            inner: VirtualBus::default()
                .with_layout(boundless_sdk::hal::ProcessLayout {
                    inputs: boundless_sdk::hal::Channels {
                        numeric: 3,
                        digital: 3,
                        ..Default::default()
                    },
                    ..Default::default()
                })
                .with_device(script),
            capture: capture.clone(),
            remaining: 0,
            send,
        };
        let builder = Controller::builder(configuration(), bus, MotionConfig::Reactive { axis: 1 });
        let cnc = if process {
            builder.process_velocity(2)
        } else {
            builder
        }
        .build()
        .unwrap();
        Self {
            cnc,
            capture,
            receive,
        }
    }

    /**
     * Inspect one full period of the script after the lifecycle acknowledgement.
     * Each command must reflect the immediately preceding exchange.
     */
    fn check(&self, running: bool) {
        self.capture.store(true, Ordering::Release);
        let mut previous = None;
        for _ in 0..WINDOW {
            let (n, commands) = self.receive.recv_timeout(Duration::from_secs(5)).unwrap();
            if let Some(last) = previous {
                assert_eq!(n, last + 1);
            }
            previous = Some(n);
            assert_eq!(
                commands[0],
                Setpoint {
                    position: 7.,
                    velocity: 0.
                }
            );
            let expected = match (running, (n - 1) % 16) {
                (false, _) => 0.,
                (true, 1 | 15) => -2.,
                (true, 3 | 5 | 7 | 9 | 11 | 13) => 0.,
                _ => 2.,
            };
            assert!(
                (commands[1].velocity - expected).abs() < 1e-9,
                "exchange {n}: {:?}",
                commands[1]
            );
        }
    }
}

impl Drop for Fixture {
    /**
     * Stop exchanging even when an assertion fails.
     */
    fn drop(&mut self) {
        self.cnc.shutdown();
    }
}

/// Configure two independent linear axes with unit targets reachable in one tick.
fn configuration() -> Configuration {
    Configuration {
        id: "process-inputs".into(),
        axes: [("X", 7.), ("Y", -3.)]
            .into_iter()
            .map(|(id, initial)| Axis {
                id: id.into(),
                initial,
            })
            .collect(),
        limits: Limits {
            velocity: 10.,
            acceleration: 10_000.,
            jerk: 100_000_000.,
            cycle: Duration::from_millis(1),
        },
    }
}

/**
 * A changing process value alone cannot activate motion.
 */
#[test]
fn process_velocity_applies_on_the_next_exchange() {
    let fixture = Fixture::new(true);
    fixture.check(false);
    fixture.cnc.start().unwrap();
    fixture.check(true);
    fixture.cnc.stop().unwrap();
    fixture.cnc.try_shutdown().unwrap();
}

/**
 * Reuse the same input mapping after both a hold and a full stop.
 */
#[test]
fn process_velocity_pause_resume_stop_restart() {
    let fixture = Fixture::new(true);
    fixture.cnc.start().unwrap();
    fixture.check(true);
    fixture.cnc.pause().unwrap();
    fixture.check(false);
    fixture.cnc.resume().unwrap();
    fixture.check(true);
    fixture.cnc.stop().unwrap();
    fixture.check(false);
    fixture.cnc.start().unwrap();
    fixture.check(true);
    fixture.cnc.stop().unwrap();
    fixture.cnc.try_shutdown().unwrap();
}

/**
 * Hardware data is ignored in software mode, including while streaming.
 */
#[test]
fn software_ownership_ignores_process_samples() {
    let fixture = Fixture::new(false);
    fixture.cnc.start().unwrap();
    fixture.check(false);
    let stream = fixture.cnc.reactive().unwrap().velocity_stream(1).unwrap();
    stream.publish(0.).unwrap();
    fixture.check(false);
    fixture.cnc.stop().unwrap();
    fixture.cnc.try_shutdown().unwrap();
}

/// Process input owns the velocity authority and rejects competing commands.
#[test]
fn process_velocity_rejects_other_velocity_authorities() {
    let fixture = Fixture::new(true);
    assert!(matches!(fixture.cnc.reactive(), Err(Error::Inhibited)));
    assert!(matches!(
        fixture.cnc.set_velocity(1.),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        fixture.cnc.start_with(StartInputs::reactive_velocity(1.)),
        Err(Error::Inhibited)
    ));
    fixture.cnc.start().unwrap();
    assert!(matches!(fixture.cnc.reactive(), Err(Error::Inhibited)));
    assert!(matches!(
        fixture.cnc.set_velocity(1.),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        fixture.cnc.start_with(StartInputs::reactive_velocity(1.)),
        Err(Error::Inhibited)
    ));
    fixture.cnc.stop().unwrap();
    fixture.cnc.try_shutdown().unwrap();
}
