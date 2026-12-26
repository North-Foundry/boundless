//! Two-axis live controller with a recording bus for motion and shutdown tests.

use boundless_cnc::{Axis, Bus, Configuration, Controller, Limits, Mode};
use boundless_hal::{DriveFault, Feedback, Setpoint};
use boundless_sim::VirtualBus;
use crossbeam_channel::{Receiver, Sender, bounded};
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

pub(super) const DEADLINE: Duration = Duration::from_secs(15);
const CYCLE: Duration = Duration::from_millis(1);
const TRACE_CAPACITY: usize = 65_536;
pub(super) type Commands = [Setpoint; 2];

/**
 * Counters and controls shared by the test and the recording bus.
 */
#[derive(Default)]
pub(super) struct Observations {
    pub(super) dropped: AtomicUsize,
    pub(super) shutdown_calls: AtomicUsize,
    pub(super) shutdown_complete: AtomicBool,
    pub(super) withhold_stationary_feedback: AtomicBool,
}

/**
 * Signals entry into bus shutdown and waits for the test to release it.
 */
pub(super) struct ShutdownGate {
    pub(super) entered: Sender<Commands>,
    pub(super) release: Receiver<()>,
}

/**
 * Wraps ideal drives and captures outgoing setpoints without blocking cyclic exchange.
 */
struct RecordingBus {
    inner: VirtualBus,
    trace: Sender<Commands>,
    observations: Arc<Observations>,
    last: Commands,
    shutdown_gate: Option<ShutdownGate>,
}

impl Bus for RecordingBus {
    /**
     * Initialize ideal drives without replacing the production controller or planner.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, cycle, feedback)
    }

    /**
     * Record bounded, nonblocking cyclic commands and optionally simulate drives
     * that have not yet settled despite receiving stationary commands.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        self.last = commands.try_into().map_err(|_| DriveFault::Batch)?;
        if self.trace.try_send(self.last).is_err() {
            self.observations.dropped.fetch_add(1, Ordering::SeqCst);
        }
        if self
            .observations
            .withhold_stationary_feedback
            .load(Ordering::SeqCst)
            && commands.iter().all(|command| command.velocity == 0.)
        {
            for drive in feedback {
                drive.velocity = 1.;
            }
        }
        Ok(())
    }

    /**
     * Disable outputs immediately, then optionally delay completion so a test
     * can distinguish invoking shutdown from waiting for it to return.
     */
    fn shutdown(&mut self) {
        self.inner.shutdown();
        self.observations
            .shutdown_calls
            .fetch_add(1, Ordering::SeqCst);
        if let Some(gate) = &self.shutdown_gate {
            let _ = gate.entered.try_send(self.last);
            let _ = gate.release.recv();
        }
        self.observations
            .shutdown_complete
            .store(true, Ordering::SeqCst);
    }
}

/**
 * The controller and the independent observations available to tests.
 */
pub(super) struct Machine {
    pub(super) cnc: Controller,
    pub(super) trace: Receiver<Commands>,
    pub(super) observations: Arc<Observations>,
}

/**
 * Configure finite per-axis limits whose braking derivatives can be observed.
 */
pub(super) fn limits() -> Limits {
    Limits {
        velocity: 40.,
        acceleration: 400.,
        jerk: 8_000.,
        cycle: CYCLE,
    }
}

/**
 * Run a real two-axis controller with independent observation of bus calls.
 */
pub(super) fn machine(inner: VirtualBus, shutdown_gate: Option<ShutdownGate>) -> Machine {
    let (sender, trace) = bounded(TRACE_CAPACITY);
    let observations = Arc::new(Observations::default());
    let bus = RecordingBus {
        inner,
        trace: sender,
        observations: Arc::clone(&observations),
        last: [Setpoint::default(); 2],
        shutdown_gate,
    };
    let cnc = Controller::builder(
        Configuration {
            id: "independent-hold-tests".into(),
            axes: ["X", "U"]
                .map(|id| Axis {
                    id: id.into(),
                    initial: 0.,
                })
                .into(),
            limits: limits(),
        },
        bus,
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    Machine {
        cnc,
        trace,
        observations,
    }
}

/**
 * Bound synchronous public calls so a lost acknowledgement fails the test.
 */
pub(super) fn invoke<T: Send + 'static>(
    cnc: &Controller,
    operation: impl FnOnce(Controller) -> T + Send + 'static,
) -> T {
    let cnc = cnc.clone();
    let (sender, receiver) = bounded(1);
    let worker = thread::spawn(move || {
        let _ = sender.send(operation(cnc));
    });
    let result = receiver
        .recv_timeout(DEADLINE)
        .expect("controller call did not complete before the deadline");
    worker.join().unwrap();
    result
}

/**
 * Poll public state or external instrumentation with a bounded failure report.
 */
pub(super) fn wait(cnc: &Controller, description: &str, mut condition: impl FnMut() -> bool) {
    let started = Instant::now();
    while !condition() {
        assert!(
            started.elapsed() < DEADLINE,
            "waiting for {description}; execution={:?}, fault={:?}",
            cnc.registry().read("/cnc/execution"),
            cnc.registry().read("/cnc/fault"),
        );
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Read both axes from one coherent public snapshot, using actual feedback.
 */
pub(super) fn actual(cnc: &Controller) -> Commands {
    let axes = cnc.registry().read("/motion/axes").unwrap();
    ["X", "U"].map(|name| Setpoint {
        position: axes[name]["actual"].as_f64().unwrap(),
        velocity: axes[name]["velocity"].as_f64().unwrap(),
    })
}

/**
 * Load enough real streamed blocks to require producer progress beyond startup.
 */
pub(super) fn start_long_program(cnc: &Controller) {
    let source = format!("G91\nG01 F2400\n{}", "X0.25 U-0.125\n".repeat(256));
    let prepared = cnc.compile(source).unwrap();
    cnc.download_auto("user/holds.bl".into(), prepared).unwrap();
    cnc.mode(Mode::Auto).unwrap();
    invoke(cnc, |cnc| cnc.play()).unwrap();
    wait(cnc, "nonzero commanded motion", || {
        actual(cnc)[0].velocity > 10.
    });
}
