//! Exercise velocity streams against a virtual bus with explicit cycle gates.

use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, DriveFault, Error, Feedback, Limits,
    SchedulingError, SchedulingStatus, Setpoint,
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc,
        atomic::{
            AtomicBool, AtomicU64, AtomicUsize,
            Ordering::{Acquire, Relaxed, Release},
        },
    },
    thread,
    time::{Duration, Instant},
};

const TIMEOUT: Duration = Duration::from_secs(5);

struct LogicalScheduler;

impl CycleScheduler for LogicalScheduler {
    /**
     * Use logical time without a platform scheduler.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "logical",
            fallback: None,
        })
    }

    /**
     * Give the actor an opportunity to process lifecycle reports.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        thread::yield_now();
        Ok(())
    }
}

#[derive(Default)]
struct GateState {
    enabled: AtomicBool,
    permits: AtomicUsize,
    arrivals: AtomicUsize,
    values: [AtomicU64; 4],
    fail: AtomicBool,
}

#[derive(Clone, Default)]
struct Gate(Arc<GateState>);

impl Gate {
    /**
     * Read the command once the gated bus has published a new arrival.
     */
    fn wait(&self, previous: usize) -> [Setpoint; 2] {
        let deadline = Instant::now() + TIMEOUT;
        while self.0.arrivals.load(Acquire) <= previous {
            assert!(Instant::now() < deadline, "bus did not advance");
            thread::yield_now();
        }
        let v = &self.0.values;
        std::array::from_fn(|i| Setpoint {
            position: f64::from_bits(v[2 * i].load(Relaxed)),
            velocity: f64::from_bits(v[2 * i + 1].load(Relaxed)),
        })
    }

    /**
     * Hold the next exchange before its preparation stage.
     */
    fn close(&self) -> (usize, [Setpoint; 2]) {
        let previous = self.0.arrivals.load(Acquire);
        self.0.enabled.store(true, Release);
        let command = self.wait(previous);
        (self.0.arrivals.load(Acquire), command)
    }

    /**
     * Release exactly one exchange and capture the following command.
     */
    fn step(&self, arrival: usize) -> [Setpoint; 2] {
        self.0.permits.fetch_add(1, Release);
        self.wait(arrival)
    }

    /**
     * Allow the actor to complete synchronous transitions.
     */
    fn open(&self) {
        self.0.enabled.store(false, Release);
    }
}

struct GatedBus {
    inner: VirtualBus,
    gate: Gate,
}

impl Bus for GatedBus {
    /**
     * Initialize the two virtual axes at their configured origins.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        period: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, period, feedback)
    }

    /**
     * Expose complete batches and optionally inject a drive fault.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        let gate = &self.gate.0;
        if gate.enabled.load(Acquire) {
            for (i, command) in commands.iter().enumerate() {
                gate.values[2 * i].store(command.position.to_bits(), Relaxed);
                gate.values[2 * i + 1].store(command.velocity.to_bits(), Relaxed);
            }
            gate.arrivals.fetch_add(1, Release);
            let deadline = Instant::now() + TIMEOUT;
            while gate.enabled.load(Acquire) {
                if gate
                    .permits
                    .try_update(Acquire, Relaxed, |n| n.checked_sub(1))
                    .is_ok()
                {
                    break;
                }
                if Instant::now() >= deadline {
                    gate.enabled.store(false, Release);
                    break;
                }
                thread::yield_now();
            }
        }
        if gate.fail.load(Acquire) {
            return Err(DriveFault::Axis(1));
        }
        self.inner.exchange(commands, outputs, feedback, inputs)
    }

    /**
     * Release the simulated drives.
     */
    fn shutdown(&mut self) {
        self.inner.shutdown();
    }
}

/**
 * Choose limits that permit a unit target to settle in one tick.
 */
fn controller(gate: &Gate) -> Controller {
    let configuration = Configuration {
        id: "velocity-stream".into(),
        axes: [("X", 7.), ("Y", -3.)]
            .into_iter()
            .map(|(id, initial)| Axis {
                id: id.into(),
                initial,
            })
            .collect(),
        // A unit velocity and its return to zero both fit within one tick.
        limits: Limits {
            velocity: 10.,
            acceleration: 10_000.,
            jerk: 100_000_000.,
            cycle: Duration::from_millis(1),
        },
    };
    Controller::builder(
        configuration,
        GatedBus {
            inner: VirtualBus::default(),
            gate: gate.clone(),
        },
        boundless_cnc::MotionConfig::Reactive { axis: 1 },
    )
    .scheduler(LogicalScheduler)
    .cycle_timing(|_| {})
    .build()
    .unwrap()
}

/**
 * Observe the terminal report with a bounded failure timeout.
 */
fn wait_state(cnc: &Controller, expected: &str) {
    let deadline = Instant::now() + TIMEOUT;
    let registry = cnc.registry();
    while registry.read("/cnc/execution").unwrap() != expected {
        assert!(
            Instant::now() < deadline,
            "execution did not reach {expected}"
        );
        thread::yield_now();
    }
}

/**
 * Verify burst replacement and expiry on exact HAL exchanges.
 */
#[test]
fn latest_publication_moves_and_expires_after_evaluations() {
    let gate = Gate::default();
    let cnc = controller(&gate);
    cnc.start().unwrap();
    let tx = cnc.reactive().unwrap().velocity_stream(100).unwrap();
    let other = tx.clone();
    let (mut arrival, initial) = gate.close();
    assert_eq!(initial[1].velocity, 0.);
    assert_eq!(gate.step(arrival)[1].velocity, 0.);
    arrival += 1;

    // All publications occur before the next evaluation.
    tx.publish(-1.).unwrap();
    other.publish(0.5).unwrap();
    tx.publish(1.).unwrap();
    let first = gate.step(arrival);
    arrival += 1;
    assert_eq!(first[0].position, 7.);
    assert_eq!(first[0].velocity, 0.);
    assert!((first[1].velocity - 1.).abs() < 1e-9);
    for _ in 1..100 {
        let command = gate.step(arrival);
        arrival += 1;
        assert!((command[1].velocity - 1.).abs() < 1e-9);
    }
    let expired = gate.step(arrival);
    assert_eq!(expired[1].velocity, 0.);
    assert!(expired[1].position > initial[1].position);
    assert_eq!(gate.step(arrival + 1)[1].position, expired[1].position);
    gate.open();
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
}

/**
 * Reject nonfinite values without displacing a pending valid request.
 */
#[test]
fn invalid_publications_do_not_replace_the_target() {
    let gate = Gate::default();
    let cnc = controller(&gate);
    cnc.start().unwrap();
    let tx = cnc.reactive().unwrap().velocity_stream(100).unwrap();
    let (arrival, _) = gate.close();
    tx.publish(-1.).unwrap();
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(tx.publish(value), Err(Error::Configuration)));
    }
    let command = gate.step(arrival);
    assert!((command[1].velocity + 1.).abs() < 1e-9);
    gate.open();
    cnc.stop().unwrap();
    cnc.try_shutdown().unwrap();
}

/**
 * Revoke all old handles at pause, stop, restart and drive failure.
 */
#[test]
fn streams_are_inhibited_outside_their_run() {
    let gate = Gate::default();
    let cnc = controller(&gate);
    assert!(matches!(
        cnc.reactive().unwrap().velocity_stream(100),
        Err(Error::Inhibited)
    ));
    cnc.start().unwrap();
    let tx = cnc.reactive().unwrap().velocity_stream(100).unwrap();
    tx.publish(1.).unwrap();
    cnc.pause().unwrap();
    assert!(matches!(tx.publish(1.), Err(Error::Inhibited)));
    assert!(matches!(
        cnc.reactive().unwrap().velocity_stream(100),
        Err(Error::Inhibited)
    ));
    cnc.resume().unwrap();
    let (arrival, held) = gate.close();
    assert_eq!(held[1].velocity, 0.);
    assert_eq!(gate.step(arrival)[1], held[1]);
    gate.open();
    assert!(matches!(tx.publish(1.), Err(Error::Inhibited)));
    let resumed = cnc.reactive().unwrap().velocity_stream(100).unwrap();
    resumed.publish(-1.).unwrap();
    cnc.stop().unwrap();
    assert!(matches!(resumed.publish(1.), Err(Error::Inhibited)));
    cnc.start().unwrap();
    assert!(matches!(tx.publish(1.), Err(Error::Inhibited)));
    assert!(matches!(resumed.publish(1.), Err(Error::Inhibited)));
    let fresh = cnc.reactive().unwrap().velocity_stream(100).unwrap();
    fresh.publish(1.).unwrap();
    gate.0.fail.store(true, Release);
    wait_state(&cnc, "faulted");
    assert!(matches!(
        fresh.publish(1.),
        Err(Error::Inhibited | Error::Unavailable)
    ));
    let _ = cnc.try_shutdown();
}
