//! Bounded executable and mixed motion streaming through the public controller.

use boundless_benchmark::measurement::allocations::{AllocationTracker, CountingAllocator};
use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, DriveFault, Execution, Feedback, Limits,
    MotionConfig, ProcessInputs, SchedulingError, SchedulingStatus, Setpoint,
};
use boundless_runtime::{InstructionContext, Runtime};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, MotionOperation,
    OperationStream, TraversalConfig, TraversalItem, TraversalPath, TraversalSequence,
    executable::{
        ExecutableInstruction, ExecutionContext, ExecutionError, InstructionCompletion,
        PlanningPolicy,
    },
    gcode::{
        Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, SchemaError,
    },
    hal::{ProcessLayout, Sample},
    process::ProcessMapping,
    state::{Access, Bindings, Component, StateDefinition, StateLifetime},
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    },
    thread::{self, ThreadId},
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const ROUNDS: usize = 300;

#[derive(Default)]
struct Observations {
    produced: AtomicUsize,
    completed: AtomicUsize,
    awaiting_input: AtomicUsize,
    ready: AtomicBool,
    enabled_transitions: AtomicUsize,
    fault_on_disable: AtomicBool,
    failed_exchanges: AtomicUsize,
    reactive_reverse: AtomicU64,
    pairs: AtomicU64,
    busy: AtomicU64,
    cycles: AtomicU64,
    peaks: AtomicUsize,
    heap: Mutex<Option<(u64, u64, u64)>>,
    producer: Mutex<Option<ThreadId>>,
    worker: Mutex<Option<ThreadId>>,
}

struct Scheduler(u64);
impl CycleScheduler for Scheduler {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "logical",
            fallback: None,
        })
    }

    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        self.0 += 1;
        if self.0.is_multiple_of(4) {
            thread::sleep(Duration::from_micros(150));
        }
        Ok(())
    }
}

struct Macro {
    definition: InstructionDefinition,
    policy: PlanningPolicy,
    observations: Arc<Observations>,
}

impl Macro {
    fn new(
        code: &str,
        policy: PlanningPolicy,
        observations: Arc<Observations>,
    ) -> Result<Self, SchemaError> {
        Ok(Self {
            definition: InstructionDefinition::builder(code).build()?,
            policy,
            observations,
        })
    }
}

impl Instruction<InstructionContext> for Macro {
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    fn declare_states(&self, component: &mut Component) {
        component.require_write::<bool>("/enabled");
        component.require_read::<bool>("/ready");
    }

    fn executable(&self) -> bool {
        true
    }

    fn execute(
        &self,
        _: &Arguments,
        context: &mut InstructionContext,
    ) -> Result<(), InstructionError> {
        context.defer(Task {
            policy: self.policy,
            observations: self.observations.clone(),
        })
    }
}

struct Task {
    policy: PlanningPolicy,
    observations: Arc<Observations>,
}

impl ExecutableInstruction for Task {
    fn planning(&self) -> PlanningPolicy {
        self.policy
    }

    async fn execute(self, ctx: ExecutionContext) -> Result<InstructionCompletion, ExecutionError> {
        ctx.write_transmitted("/enabled", true).await?;
        self.observations
            .awaiting_input
            .fetch_add(1, Ordering::Release);
        ctx.wait_until::<bool>("/ready", |ready| ready).await?;
        ctx.sleep(Duration::from_millis(20)).await?;
        ctx.write_transmitted("/enabled", false).await?;
        self.observations.completed.fetch_add(1, Ordering::Release);
        ctx.complete()
    }
}

fn dialect(
    axes: &AxisSpace,
    observations: Arc<Observations>,
) -> Result<Dialect<InstructionContext>, SchemaError> {
    boundless_standard::dialects::standard(axes)?
        .into_builder()
        .instruction(Macro::new(
            "M42",
            PlanningPolicy::Continue,
            observations.clone(),
        )?)
        .instruction(Macro::new("M43", PlanningPolicy::Barrier, observations)?)
        .build()
}

struct Program {
    next: usize,
    total: usize,
    axes: AxisSpace,
    limits: AxisKinematicLimits,
    observations: Arc<Observations>,
}

impl Iterator for Program {
    type Item = MotionOperation;

    fn next(&mut self) -> Option<Self::Item> {
        if self.next == self.total {
            return None;
        }
        let index = self.next % 7;
        self.next += 1;
        self.observations.produced.fetch_add(1, Ordering::Release);
        let line = |from, to| {
            TraversalPath::Line(
                LinearPath::new(
                    self.axes.position([from]).unwrap(),
                    self.axes.position([to]).unwrap(),
                )
                .unwrap(),
            )
        };
        Some(match index {
            0 => MotionOperation::Planned("G90 G01 X10 F120".into()),
            1 => MotionOperation::Planned("M42".into()),
            2 => MotionOperation::Planned("G01 X20 F120".into()),
            3 => MotionOperation::Planned("M43".into()),
            4 => MotionOperation::Reactive {
                path: line(20., 30.),
                limits: self.limits.clone(),
                channel: 0,
                max_advance_velocity: 2.,
                max_retract_velocity: 2.,
            },
            5 => MotionOperation::Traversal {
                sequence: TraversalSequence {
                    items: vec![TraversalItem {
                        path: line(30., 40.),
                        config: TraversalConfig {
                            periodic: None,
                            channel: 0,
                            max_duration: Duration::from_secs(30),
                            max_advance_velocity: 2.,
                            max_retract_velocity: 2.,
                            return_velocity: 2.,
                        },
                    }],
                },
                limits: self.limits.clone(),
            },
            _ => MotionOperation::Planned("G90 G01 X0 F120".into()),
        })
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let remaining = self.total - self.next;
        (remaining, Some(remaining))
    }
}
impl ExactSizeIterator for Program {}
impl Drop for Program {
    fn drop(&mut self) {
        *self.observations.producer.lock().unwrap() = Some(thread::current().id());
    }
}

struct MeasuredBus {
    inner: VirtualBus,
    observations: Arc<Observations>,
    tracker: Option<AllocationTracker>,
    at_peak: bool,
    preceding_macro: usize,
    reactive_finished: bool,
}
impl Bus for MeasuredBus {
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, cycle, feedback)
    }
    fn channel_layout(&self) -> Option<&boundless_hal::ChannelLayout> {
        self.inner.channel_layout()
    }
    fn layout(&self) -> ProcessLayout {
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
        let position = commands[0].position;
        if (position - 40.).abs() < 1e-8 && !self.at_peak {
            self.observations.peaks.fetch_add(1, Ordering::Relaxed);
            self.at_peak = true;
        } else if position < 35. {
            self.at_peak = false;
        }
        let completed = self.observations.completed.load(Ordering::Acquire);
        if completed != self.preceding_macro {
            self.preceding_macro = completed;
            self.reactive_finished = false;
        }
        if completed > 0 && completed.is_multiple_of(2) && !self.reactive_finished {
            if position >= 30. - 1e-8 {
                self.reactive_finished = true;
            } else if position > 20. + 1e-8 && commands[0].velocity < -1e-8 {
                self.observations
                    .reactive_reverse
                    .fetch_add(1, Ordering::Relaxed);
            }
        }
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        self.observations.cycles.fetch_add(1, Ordering::Release);
        Ok(())
    }
    fn shutdown(&mut self) {
        self.inner.shutdown();
        if let Some(tracker) = self.tracker.take() {
            let counts = tracker.snapshot().counters;
            drop(tracker);
            *self.observations.heap.lock().unwrap() = Some((
                counts.allocation_count,
                counts.reallocation_count,
                counts.deallocation_count,
            ));
        }
        *self.observations.worker.lock().unwrap() = Some(thread::current().id());
    }
}

struct Shutdown(Controller);
impl Drop for Shutdown {
    fn drop(&mut self) {
        let _ = self.0.try_shutdown();
    }
}

#[test]
#[ignore = "run in release: cargo test --release -p boundless-cnc --test executable_stress -- --ignored"]
fn million_cycle_executable_stream() {
    run_stream(ROUNDS, true, End::Complete);
    run_stream(1, false, End::Stop);
    run_stream(1, false, End::Fault);
}

#[test]
fn bounded_executable_stream() {
    run_stream(3, false, End::Complete);
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum End {
    Complete,
    Stop,
    Fault,
}

/**
 * A pending input wait must be cancelled by stop, even if the device later signals ready.
 */
#[test]
fn stop_cancels_waiting_macro_under_process_pressure() {
    run_stream(1, false, End::Stop);
}

/**
 * Failure of the disabling exchange must prevent confirmation and completion.
 */
#[test]
fn failed_exchange_cancels_macro_under_process_pressure() {
    run_stream(1, false, End::Fault);
}

/**
 * Retry only rejected batches, keeping accepted transactions uniquely identifiable.
 */
fn write_pairs(bindings: Bindings, observations: Arc<Observations>, done: Arc<AtomicBool>) -> u64 {
    let integer = bindings.write::<i64>("/pair").unwrap();
    let numeric = bindings.write::<f64>("/numeric").unwrap();
    let mut accepted = 0;
    while !done.load(Ordering::Acquire) {
        let mut transaction = bindings.transaction();
        transaction.set(&integer, accepted + 1).unwrap();
        transaction.set(&numeric, (accepted + 1) as f64).unwrap();
        match transaction.commit() {
            Ok(()) => accepted += 1,
            Err(boundless_state::Error::OutputBusy) => {
                observations.busy.fetch_add(1, Ordering::Relaxed);
                thread::yield_now();
            }
            Err(error) => panic!("process transaction: {error:?}"),
        }
        // Bound host load while continuously exercising the handoff.
        if accepted > 0 && accepted % 16 == 0 {
            thread::sleep(Duration::from_micros(100));
        }
    }
    accepted as u64
}

/**
 * Execute a finite mixed stream with process I/O, pause and terminal variants.
 */
fn run_stream(rounds: usize, stress: bool, end: End) {
    let observations = Arc::new(Observations::default());
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let limit = AxisKinematicLimit::new(Some(5.), Some(50.), Some(50.), Some(500.)).unwrap();
    let limits = AxisKinematicLimits::new(axes.clone(), [limit]).unwrap();
    let motion = MotionConfig::stream(
        OperationStream::new(
            Program {
                next: 0,
                total: rounds * 7,
                axes,
                limits,
                observations: observations.clone(),
            },
            1,
        ),
        |_| true,
    )
    .queue_capacity(1);

    let observed = observations.clone();
    let mut builder = Runtime::builder(&["X".into()], move |axes| dialect(axes, observed)).unwrap();
    let authority = builder.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new("/enabled", false)
            .lifetime(StateLifetime::Runtime)
            .external_access(boundless_sdk::state::Access::ReadOnly)
            .allow_read(&authority)
            .allow_write(&authority),
    );
    component.require_read::<bool>("/enabled");
    component.declare(
        StateDefinition::<bool>::uninitialized("/ready")
            .lifetime(StateLifetime::ProcessInput)
            .external_access(Access::ReadWrite)
            .allow_write(&authority),
    );
    component.require_write::<bool>("/ready");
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
    let component_id = builder.add_component(&authority, component);
    for code in ["M42", "M43"] {
        builder.allow_write(code, "/enabled").unwrap();
        builder.allow_read(code, "/ready").unwrap();
    }
    let runtime = builder.link().unwrap();
    let registry = runtime.registry();
    let mut channels = ProcessLayout::builder();
    let demand = channels.input::<f64>("demand").unwrap();
    let ready = channels.input::<bool>("ready").unwrap();
    let enabled = channels.output::<bool>("enabled").unwrap();
    let pair = channels.output::<i64>("pair").unwrap();
    let fanout = channels.output::<i64>("fanout").unwrap();
    let numeric = channels.output::<f64>("numeric").unwrap();
    let layout = channels.build().unwrap();
    let bindings = runtime.bindings(component_id).unwrap().clone();
    let mapping = ProcessMapping::builder(registry, bindings.clone())
        .input("/ready", ready)
        .output("/enabled", enabled)
        .output("/pair", pair)
        .output("/pair", fanout)
        .output("/numeric", numeric)
        .build()
        .unwrap();
    let observed = observations.clone();
    let mut last_pair = 0;
    let mut last_enabled = false;
    let bus = MeasuredBus {
        inner: VirtualBus::default()
            .with_channels(layout)
            .with_device(move |outputs, inputs| {
                let current_enabled = enabled.get(outputs)?;
                if last_enabled
                    && !current_enabled
                    && observed.fault_on_disable.load(Ordering::Acquire)
                {
                    observed.failed_exchanges.fetch_add(1, Ordering::Release);
                    return Err(DriveFault::Axis(0));
                }
                if last_enabled != current_enabled {
                    observed.enabled_transitions.fetch_add(1, Ordering::Release);
                    last_enabled = current_enabled;
                }
                let current_pair = pair.get(outputs)?;
                assert_eq!(current_pair, fanout.get(outputs)?);
                assert_eq!(current_pair as f64, numeric.get(outputs)?);
                if current_pair != last_pair {
                    assert_eq!(current_pair, last_pair + 1, "accepted transaction lost");
                    last_pair = current_pair;
                    observed.pairs.store(last_pair as u64, Ordering::Release);
                }
                ready.set(
                    inputs,
                    Sample::Value(current_enabled && observed.ready.load(Ordering::Acquire)),
                )?;
                let request = if inputs.exchange() % 120 < 30 {
                    -1.
                } else {
                    1.
                };
                demand.set(inputs, Sample::Value(request))
            }),
        observations: observations.clone(),
        tracker: None,
        at_peak: false,
        preceding_macro: 0,
        reactive_finished: false,
    };
    let cnc = Shutdown(
        Controller::builder(
            Configuration {
                id: "executable-stress".into(),
                axes: vec![Axis {
                    id: "X".into(),
                    initial: 0.,
                }],
                limits: Limits {
                    velocity: 20.,
                    acceleration: 200.,
                    jerk: 2000.,
                    cycle: Duration::from_millis(10),
                },
            },
            bus,
            motion,
        )
        .dialect(move |_| Ok(runtime))
        .process_mapping(mapping)
        .scheduler(Scheduler(0))
        .build()
        .unwrap(),
    );
    thread::sleep(Duration::from_millis(20));
    let preloaded = observations.produced.load(Ordering::Acquire);
    assert!(preloaded > 0 && preloaded <= 16, "preloaded {preloaded}");
    cnc.0.start().unwrap();
    let deadline = Instant::now() + Duration::from_secs(if stress { 600 } else { 30 });
    let done = Arc::new(AtomicBool::new(false));
    // Ensure the writer is stopped before controller teardown, even on assertion failure.
    struct EndWrites(Arc<AtomicBool>);
    impl Drop for EndWrites {
        fn drop(&mut self) {
            self.0.store(true, Ordering::Release);
        }
    }
    let writer = {
        let observed = observations.clone();
        let done = done.clone();
        thread::spawn(move || write_pairs(bindings, observed, done))
    };
    let _end_writes = EndWrites(done.clone());
    wait_until(deadline, || {
        observations.awaiting_input.load(Ordering::Acquire) == 1
    });
    wait_until(deadline, || {
        observations.pairs.load(Ordering::Acquire) >= 16
    });
    wait_until(deadline, || observations.busy.load(Ordering::Acquire) > 0);
    match end {
        End::Complete => {
            cnc.0.pause().unwrap();
            let target = observations.cycles.load(Ordering::Acquire) + 32;
            observations.ready.store(true, Ordering::Release);
            wait_until(deadline, || {
                observations.cycles.load(Ordering::Acquire) >= target
            });
            assert_eq!(observations.completed.load(Ordering::Acquire), 0);
            assert_eq!(observations.enabled_transitions.load(Ordering::Acquire), 1);
            cnc.0.resume().unwrap();
            wait_until(deadline, || {
                if let Some(status) = cnc.0.operation_status() {
                    assert_ne!(status.overall, Execution::Faulted, "{status:?}");
                    status.overall == Execution::Completed
                } else {
                    false
                }
            });
        }
        End::Stop => {
            cnc.0.stop().unwrap();
            observations.ready.store(true, Ordering::Release);
            let target = observations.cycles.load(Ordering::Acquire) + 32;
            wait_until(deadline, || {
                observations.cycles.load(Ordering::Acquire) >= target
            });
            assert_eq!(cnc.0.registry().read("/cnc/execution").unwrap(), "stopped");
            assert_eq!(observations.completed.load(Ordering::Acquire), 0);
            assert_eq!(observations.enabled_transitions.load(Ordering::Acquire), 1);
        }
        End::Fault => {
            // Stop the external producer while the macro remains blocked on input.
            // It must drain its last admitted group before triggering failed HAL I/O.
        }
    }
    done.store(true, Ordering::Release);
    let accepted = writer.join().unwrap();
    wait_until(deadline, || {
        observations.pairs.load(Ordering::Acquire) == accepted
    });
    if end == End::Fault {
        observations.fault_on_disable.store(true, Ordering::Release);
        observations.ready.store(true, Ordering::Release);
        wait_until(deadline, || {
            cnc.0.registry().read("/cnc/execution").unwrap() == "faulted"
        });
        assert_eq!(observations.failed_exchanges.load(Ordering::Acquire), 1);
        assert_eq!(observations.completed.load(Ordering::Acquire), 0);
        assert_eq!(observations.enabled_transitions.load(Ordering::Acquire), 1);
        assert!(matches!(
            cnc.0.try_shutdown(),
            Err(boundless_cnc::ShutdownError::Motion("DRIVE_FAULT"))
        ));
    } else {
        cnc.0.try_shutdown().unwrap();
    }
    let cycles = observations.cycles.load(Ordering::Relaxed);
    if stress {
        assert!(cycles >= 1_000_000, "only {cycles} cycles");
    }
    if end == End::Complete {
        assert_eq!(observations.produced.load(Ordering::Acquire), rounds * 7);
        assert_eq!(observations.completed.load(Ordering::Acquire), rounds * 2);
        assert_eq!(
            observations.enabled_transitions.load(Ordering::Acquire),
            rounds * 4
        );
        assert_eq!(observations.peaks.load(Ordering::Relaxed), rounds);
        assert!(observations.reactive_reverse.load(Ordering::Relaxed) >= rounds as u64);
    }
    assert_eq!(*observations.heap.lock().unwrap(), Some((0, 0, 0)));
    eprintln!(
        "cycles={cycles} transactions={accepted} busy={} reactive_reverse={} heap={:?}",
        observations.busy.load(Ordering::Relaxed),
        observations.reactive_reverse.load(Ordering::Relaxed),
        *observations.heap.lock().unwrap()
    );
    let producer = *observations.producer.lock().unwrap();
    let worker = *observations.worker.lock().unwrap();
    assert!(producer.is_some() && worker.is_some());
    assert_ne!(producer, worker);
}

/**
 * Wait for lifecycle and I/O observations without depending on report cadence.
 */
#[track_caller]
fn wait_until(deadline: Instant, mut condition: impl FnMut() -> bool) {
    while !condition() {
        assert!(Instant::now() < deadline, "executable stream timed out");
        thread::sleep(Duration::from_micros(100));
    }
}
