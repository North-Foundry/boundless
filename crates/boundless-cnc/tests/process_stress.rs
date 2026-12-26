//! Verify cyclic reaction to HAL feedback during concurrent process I/O.

use boundless_benchmark::measurement::allocations::{
    AllocationCounters, AllocationTracker, CountingAllocator,
};
use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, DriveFault, Feedback, Limits,
    MotionConfig, ProcessInputs, ProcessLayout, ProcessOutputs, SchedulingError, SchedulingStatus,
    Setpoint,
};
use boundless_sdk::{
    hal::{ChannelLayout, Sample},
    process::ProcessMapping,
    state::{Access, Bindings, Component, Registry, StateDefinition, StateLifetime, StateSchema},
};
use boundless_sim::VirtualBus;
use boundless_state::Error;
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const WRITES: i64 = 512;
const TIMEOUT: Duration = Duration::from_secs(30);

#[derive(Default)]
struct Observations {
    gate: AtomicBool,
    parked: AtomicBool,
    checking: AtomicBool,
    checking_hold: AtomicBool,
    held: AtomicU64,
    cycles: AtomicU64,
    checked: AtomicU64,
    reversals: AtomicU64,
    overlapping_writes: AtomicU64,
    pairs: AtomicU64,
    flags: AtomicU64,
    heap: Mutex<Option<AllocationCounters>>,
}

struct LogicalScheduler(u64, Arc<Observations>);

impl CycleScheduler for LogicalScheduler {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "logical",
            fallback: None,
        })
    }

    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        // A test-controlled cutoff makes two writes between exchanges deterministic.
        if self.1.gate.load(Ordering::Acquire) {
            self.1.parked.store(true, Ordering::Release);
            while self.1.gate.load(Ordering::Acquire) {
                thread::yield_now();
            }
            self.1.parked.store(false, Ordering::Release);
        }
        self.0 += 1;
        if self.0.is_multiple_of(16) {
            thread::sleep(Duration::from_micros(100));
        } else {
            thread::yield_now();
        }
        Ok(())
    }
}

/**
 * The configured acceleration and jerk allow this signed target in one tick.
 */
fn demand(exchange: u64) -> f64 {
    if exchange.is_multiple_of(2) { -2. } else { 2. }
}

struct ObservedBus {
    inner: VirtualBus,
    observations: Arc<Observations>,
    tracker: Option<AllocationTracker>,
    previous_pair: i64,
    previous_flag: bool,
    previous_velocity: f64,
}

impl Bus for ObservedBus {
    fn initialize(
        &mut self,
        axes: &[Axis],
        period: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, period, feedback)
    }

    fn channel_layout(&self) -> Option<&ChannelLayout> {
        self.inner.channel_layout()
    }

    fn layout(&self) -> ProcessLayout {
        self.inner.layout()
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.tracker.get_or_insert_with(AllocationTracker::start);
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        let pair = outputs.integer(0)?;
        assert_eq!(outputs.integer(1)?, pair, "fan-out changed partially");
        assert_eq!(outputs.numeric(0)?, pair as f64, "transaction split");
        let flag = outputs.digital(0)?;
        let pair_changed = pair != self.previous_pair;
        let flag_changed = flag != self.previous_flag;
        if pair_changed {
            assert_eq!(pair, self.previous_pair + 1, "accepted pair was lost");
            self.previous_pair = pair;
            self.observations.pairs.fetch_add(1, Ordering::Release);
        }
        if flag_changed {
            self.previous_flag = flag;
            self.observations.flags.fetch_add(1, Ordering::Release);
        }
        let velocity = commands[0].velocity;
        if self.observations.checking.load(Ordering::Acquire) {
            let expected = demand(inputs.exchange() - 1);
            assert!(
                (velocity - expected).abs() < 1e-9,
                "exchange {}: velocity {velocity}, expected {expected}",
                inputs.exchange()
            );
            self.observations.checked.fetch_add(1, Ordering::Relaxed);
            if velocity * self.previous_velocity < 0. {
                self.observations.reversals.fetch_add(1, Ordering::Relaxed);
            }
            if pair_changed || flag_changed {
                self.observations
                    .overlapping_writes
                    .fetch_add(1, Ordering::Relaxed);
            }
        }
        if self.observations.checking_hold.load(Ordering::Acquire) {
            assert_eq!(velocity, 0., "paused reactive axis moved");
            self.observations.held.fetch_add(1, Ordering::Relaxed);
        }
        self.previous_velocity = velocity;
        self.observations.cycles.fetch_add(1, Ordering::Release);
        Ok(())
    }

    fn shutdown(&mut self) {
        self.inner.shutdown();
        if let Some(tracker) = self.tracker.take() {
            let counters = tracker.snapshot().counters;
            drop(tracker);
            *self.observations.heap.lock().unwrap() = Some(counters);
        }
    }
}

struct Machine {
    cnc: Controller,
    bindings: Bindings,
    observations: Arc<Observations>,
}

impl Machine {
    /**
     * Map three independently typed states and a direct reactive input.
     */
    fn new() -> Self {
        let registry = Registry::new();
        let authority = registry.authority();
        let mut component = Component::default();
        component.declare(
            StateDefinition::<f64>::uninitialized("/demand")
                .lifetime(StateLifetime::ProcessInput)
                .external_access(Access::ReadWrite)
                .allow_read(&authority)
                .allow_write(&authority),
        );
        component.require_read_write::<f64>("/demand");
        component.declare(
            StateDefinition::new("/pair", 0_i64)
                .lifetime(StateLifetime::Runtime)
                .external_access(Access::ReadOnly)
                .allow_read(&authority)
                .allow_write(&authority),
        );
        component.require_read_write::<i64>("/pair");
        component.declare(
            StateDefinition::new("/numeric", 0_f64)
                .lifetime(StateLifetime::Runtime)
                .external_access(Access::ReadOnly)
                .allow_read(&authority)
                .allow_write(&authority),
        );
        component.require_read_write::<f64>("/numeric");
        component.declare(
            StateDefinition::new("/flag", false)
                .lifetime(StateLifetime::Runtime)
                .external_access(Access::ReadOnly)
                .allow_read(&authority)
                .allow_write(&authority),
        );
        component.require_read_write::<bool>("/flag");
        let mut schema = StateSchema::default();
        let id = schema.add(&authority, component);
        let linked = registry.link(schema).unwrap();
        let bindings = linked.bindings(id).unwrap().clone();
        let mut channels = ProcessLayout::builder();
        let input = channels.input::<f64>("demand").unwrap();
        let pair = channels.output::<i64>("pair").unwrap();
        let mirror = channels.output::<i64>("mirror").unwrap();
        let numeric = channels.output::<f64>("numeric").unwrap();
        let flag = channels.output::<bool>("flag").unwrap();
        let layout = channels.build().unwrap();
        let mapping = ProcessMapping::builder(registry, bindings.clone())
            .input("/demand", input)
            .output("/pair", pair)
            .output("/pair", mirror)
            .output("/numeric", numeric)
            .output("/flag", flag)
            .build()
            .unwrap();
        let observations = Arc::new(Observations::default());
        let bus = ObservedBus {
            inner: VirtualBus::default()
                .with_channels(layout)
                .with_device(move |_, inputs| {
                    input.set(inputs, Sample::Value(demand(inputs.exchange())))
                }),
            observations: observations.clone(),
            tracker: None,
            previous_pair: 0,
            previous_flag: false,
            previous_velocity: 0.,
        };
        let cnc = Controller::builder(
            Configuration {
                id: "process-stress".into(),
                axes: vec![Axis {
                    id: "X".into(),
                    initial: 0.,
                }],
                limits: Limits {
                    velocity: 10.,
                    acceleration: 10_000.,
                    jerk: 100_000_000.,
                    cycle: Duration::from_millis(1),
                },
            },
            bus,
            MotionConfig::Reactive { axis: 0 },
        )
        .process_mapping(mapping)
        .process_velocity(0)
        .scheduler(LogicalScheduler(0, observations.clone()))
        .build()
        .unwrap();
        Self {
            cnc,
            bindings,
            observations,
        }
    }

    /**
     * Submit a correlated integer and numeric value in one authorized batch.
     */
    fn write_pair(&self, value: i64) -> Result<(), Error> {
        let mut transaction = self.bindings.transaction();
        transaction.set(&self.bindings.write::<i64>("/pair").unwrap(), value)?;
        transaction.set(
            &self.bindings.write::<f64>("/numeric").unwrap(),
            value as f64,
        )?;
        transaction.commit()
    }
}

impl Drop for Machine {
    fn drop(&mut self) {
        self.observations.gate.store(false, Ordering::Release);
        let _ = self.cnc.try_shutdown();
    }
}

/**
 * Wait for observation with a bounded wall-clock timeout.
 */
fn wait_for(mut condition: impl FnMut() -> bool) {
    let deadline = Instant::now() + TIMEOUT;
    while !condition() {
        assert!(Instant::now() < deadline, "process stress timed out");
        thread::sleep(Duration::from_micros(100));
    }
}

/**
 * Retry only explicit backpressure while preserving the original update.
 */
fn retry(mut write: impl FnMut() -> Result<(), Error>) -> u64 {
    let deadline = Instant::now() + TIMEOUT;
    let mut busy = 0;
    loop {
        match write() {
            Ok(()) => return busy,
            Err(Error::OutputBusy) => {
                busy += 1;
                assert!(Instant::now() < deadline, "output never became available");
                thread::yield_now();
            }
            Err(error) => panic!("unexpected write error: {error:?}"),
        }
    }
}

/**
 * Check every sampled reversal under competing transactions and single writes.
 */
#[test]
fn reactive_feedback_has_priority_under_output_pressure() {
    let machine = Machine::new();
    let observations = &machine.observations;
    machine.cnc.start().unwrap();
    let target = observations.cycles.load(Ordering::Acquire) + 32;
    wait_for(|| observations.cycles.load(Ordering::Acquire) >= target);
    observations.checking.store(true, Ordering::Release);

    observations.gate.store(true, Ordering::Release);
    wait_for(|| observations.parked.load(Ordering::Acquire));
    machine.write_pair(1).unwrap();
    assert!(matches!(machine.write_pair(2), Err(Error::OutputBusy)));
    let numeric = machine.bindings.write::<f64>("/numeric").unwrap();
    assert!(matches!(numeric.write(-1.), Err(Error::OutputBusy)));
    assert_eq!(
        machine
            .bindings
            .read::<i64>("/pair")
            .unwrap()
            .read()
            .unwrap(),
        1
    );
    assert_eq!(
        machine
            .bindings
            .read::<f64>("/numeric")
            .unwrap()
            .read()
            .unwrap(),
        1.
    );
    let flag = machine.bindings.write::<bool>("/flag").unwrap();
    flag.write(true).unwrap();
    assert!(matches!(flag.write(false), Err(Error::OutputBusy)));
    observations.gate.store(false, Ordering::Release);

    let (pair_busy, flag_busy) = thread::scope(|scope| {
        let pairs = scope.spawn(|| {
            (2..=WRITES)
                .map(|value| retry(|| machine.write_pair(value)))
                .sum::<u64>()
        });
        let flags = scope.spawn(|| {
            (2..=WRITES)
                .map(|value| retry(|| flag.write(value % 2 != 0)))
                .sum::<u64>()
        });
        (pairs.join().unwrap(), flags.join().unwrap())
    });
    wait_for(|| {
        observations.pairs.load(Ordering::Acquire) == WRITES as u64
            && observations.flags.load(Ordering::Acquire) == WRITES as u64
    });
    let input = machine.bindings.read::<f64>("/demand").unwrap();
    wait_for(|| matches!(input.read(), Ok(-2. | 2.)));
    observations.checking.store(false, Ordering::Release);
    machine.cnc.pause().unwrap();
    observations.checking_hold.store(true, Ordering::Release);
    let target = observations.cycles.load(Ordering::Acquire) + 32;
    wait_for(|| observations.cycles.load(Ordering::Acquire) >= target);
    observations.checking_hold.store(false, Ordering::Release);
    machine.cnc.resume().unwrap();
    let target = observations.cycles.load(Ordering::Acquire) + 32;
    wait_for(|| observations.cycles.load(Ordering::Acquire) >= target);
    observations.checking.store(true, Ordering::Release);
    let target = observations.cycles.load(Ordering::Acquire) + 512;
    wait_for(|| observations.cycles.load(Ordering::Acquire) >= target);
    observations.checking.store(false, Ordering::Release);
    machine.cnc.stop().unwrap();
    machine.cnc.try_shutdown().unwrap();
    assert!(observations.held.load(Ordering::Relaxed) >= 32);
    assert!(observations.checked.load(Ordering::Relaxed) >= WRITES as u64);
    assert!(observations.reversals.load(Ordering::Relaxed) >= WRITES as u64);
    assert!(observations.overlapping_writes.load(Ordering::Relaxed) >= WRITES as u64);
    assert_eq!(
        *observations.heap.lock().unwrap(),
        Some(AllocationCounters::default())
    );
    eprintln!(
        "process pressure: pairs={WRITES} flags={WRITES} busy={pair_busy}/{flag_busy} checked={} reversals={} held={} overlapping={} heap={:?}",
        observations.checked.load(Ordering::Relaxed),
        observations.reversals.load(Ordering::Relaxed),
        observations.held.load(Ordering::Relaxed),
        observations.overlapping_writes.load(Ordering::Relaxed),
        *observations.heap.lock().unwrap()
    );
}
