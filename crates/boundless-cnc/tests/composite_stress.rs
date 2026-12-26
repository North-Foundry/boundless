//! Exercise composite lifecycle through the production controller and HAL.

use boundless_benchmark::measurement::allocations::{
    AllocationCounters, AllocationTracker, CountingAllocator,
};
use boundless_cnc::{
    Axis, AxisOwnership, Bus, Configuration, Controller, CycleScheduler, DriveFault, Error,
    Feedback, Limits, Mode, MotionConfig, ProcessInputs, SchedulingError, SchedulingStatus,
    Setpoint, StartInputs,
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const RUNS: usize = 1000;
const TIMEOUT: Duration = Duration::from_secs(10);
const ORIGINS: [f64; 3] = [7., -3., 11.];

#[derive(Default)]
struct Observations {
    initializations: AtomicU64,
    shutdowns: AtomicU64,
    scheduler_prepares: AtomicU64,
    exchanges: AtomicU64,
    simultaneous: AtomicU64,
    delayed_feedback: AtomicU64,
    moving: AtomicBool,
    allocations: std::sync::Mutex<Option<AllocationCounters>>,
}

// Logical time advances without waiting for the configured physical period.
struct LogicalScheduler(u64, Arc<Observations>);

impl CycleScheduler for LogicalScheduler {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        self.1.scheduler_prepares.fetch_add(1, Ordering::Relaxed);
        Ok(SchedulingStatus {
            policy: "logical",
            fallback: None,
        })
    }

    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        self.0 += 1;
        if self.0.is_multiple_of(32) {
            // Let the independent producer replenish its bounded stream.
            thread::sleep(Duration::from_micros(50));
        } else {
            thread::yield_now();
        }
        Ok(())
    }
}

struct MeasuredBus {
    inner: VirtualBus,
    observations: Arc<Observations>,
    tracker: Option<AllocationTracker>,
    reactive_moving: bool,
    settling_delay: usize,
}

impl Bus for MeasuredBus {
    fn initialize(
        &mut self,
        axes: &[Axis],
        period: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.observations
            .initializations
            .fetch_add(1, Ordering::Relaxed);
        let mut axes = axes.to_vec();
        for (axis, origin) in axes.iter_mut().zip(ORIGINS) {
            axis.initial = origin;
        }
        self.inner.initialize(&axes, period, feedback)
    }

    fn layout(&self) -> boundless_sdk::hal::ProcessLayout {
        self.inner.layout()
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.tracker.get_or_insert_with(AllocationTracker::start);
        let result = self.inner.exchange(commands, outputs, feedback, inputs);
        if commands[1].velocity == 0. && self.reactive_moving {
            self.settling_delay = 8;
        }
        self.reactive_moving = commands[1].velocity != 0.;
        if !self.reactive_moving && self.settling_delay > 0 {
            self.settling_delay -= 1;
            feedback[1].velocity = 0.1;
            self.observations
                .delayed_feedback
                .fetch_add(1, Ordering::Relaxed);
        }
        let moving = commands[0].velocity != 0. && commands[1].velocity != 0.;
        if moving {
            self.observations
                .simultaneous
                .fetch_add(1, Ordering::Relaxed);
        }
        self.observations.moving.store(moving, Ordering::Release);
        self.observations.exchanges.fetch_add(1, Ordering::Relaxed);
        assert_eq!(commands[2].position, ORIGINS[2]);
        assert_eq!(commands[2].velocity, 0.);
        result
    }

    fn shutdown(&mut self) {
        self.inner.shutdown();
        self.observations.shutdowns.fetch_add(1, Ordering::Relaxed);
        if let Some(tracker) = self.tracker.take() {
            let counters = tracker.snapshot().counters;
            drop(tracker);
            *self.observations.allocations.lock().unwrap() = Some(counters);
        }
    }
}

struct Machine {
    cnc: Controller,
    observations: Arc<Observations>,
}

impl Machine {
    fn new() -> Self {
        Self::configured(false)
    }

    /**
     * Preserve the same scheduler, bus and heap tracker for both authorities.
     */
    fn configured(process: bool) -> Self {
        let observations = Arc::new(Observations::default());
        let config = Configuration {
            id: "composite-stress".into(),
            axes: ["X", "R", "Z"]
                .map(|id| Axis {
                    id: id.into(),
                    initial: 0.,
                })
                .into(),
            limits: Limits {
                velocity: 100.,
                acceleration: 10000.,
                jerk: 1000000.,
                cycle: Duration::from_millis(10),
            },
        };
        let builder = Controller::builder(
            config,
            MeasuredBus {
                inner: if process {
                    VirtualBus::default()
                        .with_layout(boundless_sdk::hal::ProcessLayout {
                            inputs: boundless_sdk::hal::Channels {
                                numeric: 4,
                                ..Default::default()
                            },
                            ..Default::default()
                        })
                        .with_device(|_, inputs| {
                            inputs.set_numeric(3, boundless_sdk::hal::Sample::Value(3.))
                        })
                } else {
                    VirtualBus::default()
                },
                observations: Arc::clone(&observations),
                tracker: None,
                reactive_moving: false,
                settling_delay: 0,
            },
            MotionConfig::composite(
                AxisOwnership::new(3, &[0]).unwrap(),
                1,
                |planned, reactive| planned.owns(0) && reactive.owns(1),
            ),
        )
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(LogicalScheduler(0, Arc::clone(&observations)))
        .cycle_timing(|_| {});
        let cnc = if process {
            builder.process_velocity(3)
        } else {
            builder
        }
        .build()
        .unwrap();
        Self { cnc, observations }
    }

    fn download(&self, source: &str) {
        let program = self.cnc.compile(source.into()).unwrap();
        self.cnc.download_mdi(program).unwrap();
    }

    fn wait(&self, condition: impl Fn() -> bool) {
        let deadline = Instant::now() + TIMEOUT;
        while !condition() {
            if Instant::now() >= deadline {
                let state = self.cnc.registry();
                panic!(
                    "controller condition timed out: execution={:?} fault={:?} X={:?}",
                    state.read("/cnc/execution"),
                    state.read("/cnc/fault"),
                    state.read("/motion/axes/X/commanded")
                );
            }
            thread::sleep(Duration::from_micros(100));
        }
    }

    fn shutdown(&self) {
        self.cnc.try_shutdown().unwrap();
        let counters = self.observations.allocations.lock().unwrap().unwrap();
        assert_eq!(counters, AllocationCounters::default());
        assert_eq!(self.observations.initializations.load(Ordering::Relaxed), 1);
        assert_eq!(self.observations.shutdowns.load(Ordering::Relaxed), 1);
        assert_eq!(
            self.observations.scheduler_prepares.load(Ordering::Relaxed),
            1
        );
    }
}

impl Drop for Machine {
    fn drop(&mut self) {
        let _ = self.cnc.try_shutdown();
    }
}

// One bus and one cyclic worker persist across all activations and retirements.
#[test]
#[ignore = "run in release mode for 1000 full composite cycles"]
fn thousand_stop_restart_cycles() {
    let machine = Machine::new();
    machine.download("G91 G01 X1000 F600");
    machine.cnc.mode(Mode::Mdi).unwrap();
    let reactive = machine.cnc.reactive().unwrap();
    for run in 0..RUNS {
        let target = if run % 2 == 0 { 3. } else { -3. };
        machine
            .cnc
            .start_with(StartInputs::reactive_velocity(target))
            .unwrap();
        machine.wait(|| machine.observations.moving.load(Ordering::Acquire));
        reactive.set_velocity(target / 2.).unwrap();
        machine.cnc.stop().unwrap();
        assert!(!machine.observations.moving.load(Ordering::Acquire));
        // Alternate immediate replay with replacement of the selected buffer.
        if run % 2 == 0 {
            machine.download("G91 G01 X1000 F600");
        }
    }
    machine.shutdown();
    let exchanges = machine.observations.exchanges.load(Ordering::Relaxed);
    let simultaneous = machine.observations.simultaneous.load(Ordering::Relaxed);
    assert!(simultaneous >= RUNS as u64);
    let counts = machine.observations.allocations.lock().unwrap().unwrap();
    eprintln!(
        "runs={RUNS} exchanges={exchanges} simultaneous={simultaneous} initializations={} shutdowns={} scheduler_prepares={} allocations={} reallocations={} deallocations={}",
        machine.observations.initializations.load(Ordering::Relaxed),
        machine.observations.shutdowns.load(Ordering::Relaxed),
        machine
            .observations
            .scheduler_prepares
            .load(Ordering::Relaxed),
        counts.allocation_count,
        counts.reallocation_count,
        counts.deallocation_count
    );
}

#[test]
fn completion_waits_for_zero_reactive_target() {
    let machine = Machine::new();
    machine.download("G91 G01 X0.1 F600");
    machine.cnc.mode(Mode::Mdi).unwrap();
    machine
        .cnc
        .start_with(StartInputs::reactive_velocity(3.))
        .unwrap();
    let state = machine.cnc.registry();
    machine.wait(|| {
        state
            .read("/motion/axes/X/commanded")
            .unwrap()
            .as_f64()
            .unwrap()
            >= 7.1 - 1e-9
    });
    assert_eq!(state.read("/cnc/execution").unwrap(), "running");
    machine.cnc.reactive().unwrap().set_velocity(0.).unwrap();
    machine.wait(|| state.read("/cnc/execution").unwrap() == "completed");
    assert!(
        machine
            .observations
            .delayed_feedback
            .load(Ordering::Relaxed)
            >= 8
    );
    machine.shutdown();
}

/**
 * A nonzero hardware target cannot start either child. The mapping survives
 * a coordinated hold and a full composite rebuild without heap traffic.
 */
#[test]
fn process_velocity_follows_composite_lifecycle() {
    let machine = Machine::configured(true);
    machine.download("G91 G01 X1000 F600");
    machine.cnc.mode(Mode::Mdi).unwrap();
    assert!(matches!(
        machine.cnc.play_with_velocity(1.),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        machine.cnc.start_with(StartInputs::reactive_velocity(0.)),
        Err(Error::Inhibited)
    ));
    assert!(matches!(machine.cnc.reactive(), Err(Error::Inhibited)));
    for _ in 0..3 {
        machine.cnc.start().unwrap();
        machine.wait(|| machine.observations.moving.load(Ordering::Acquire));
        assert!(matches!(
            machine.cnc.set_velocity(0.),
            Err(Error::Inhibited)
        ));
        machine.cnc.pause().unwrap();
        assert!(!machine.observations.moving.load(Ordering::Acquire));
        machine.cnc.resume().unwrap();
        machine.wait(|| machine.observations.moving.load(Ordering::Acquire));
        machine.cnc.stop().unwrap();
        assert!(!machine.observations.moving.load(Ordering::Acquire));
    }
    machine.shutdown();
}
