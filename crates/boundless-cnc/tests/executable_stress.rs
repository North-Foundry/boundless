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
    hal::ProcessLayout,
    process::ProcessMapping,
    state::{Component, StateDefinition, StateLifetime},
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, AtomicUsize, Ordering},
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
        self.observations.cycles.fetch_add(1, Ordering::Relaxed);
        self.inner.exchange(commands, outputs, feedback, inputs)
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
    run_stream(ROUNDS, true);
}

#[test]
fn bounded_executable_stream() {
    run_stream(3, false);
}

fn run_stream(rounds: usize, stress: bool) {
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
    let component_id = builder.add_component(&authority, component);
    for code in ["M42", "M43"] {
        builder.allow_write(code, "/enabled").unwrap();
    }
    let runtime = builder.link().unwrap();
    let registry = runtime.registry();
    let mut channels = ProcessLayout::builder();
    let demand = channels.input::<f64>("demand").unwrap();
    let enabled = channels.output::<bool>("enabled").unwrap();
    let layout = channels.build().unwrap();
    let mapping =
        ProcessMapping::builder(registry, runtime.bindings(component_id).unwrap().clone())
            .output("/enabled", enabled)
            .build()
            .unwrap();
    let bus = MeasuredBus {
        inner: VirtualBus::default()
            .with_channels(layout)
            .with_device(move |outputs, inputs| {
                let _ = enabled.get(outputs)?;
                demand.set(inputs, boundless_hal::Sample::Value(1.))
            }),
        observations: observations.clone(),
        tracker: None,
        at_peak: false,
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
    let deadline = Instant::now() + Duration::from_secs(600);
    let mut paused = false;
    loop {
        if let Some(status) = cnc.0.operation_status() {
            assert_ne!(status.overall, Execution::Faulted, "{status:?}");
            if status.overall == Execution::Completed {
                break;
            }
        }
        if !paused && observations.completed.load(Ordering::Acquire) >= 2 {
            cnc.0.pause().unwrap();
            thread::sleep(Duration::from_millis(5));
            cnc.0.resume().unwrap();
            paused = true;
        }
        assert!(Instant::now() < deadline, "executable stream timed out");
        thread::sleep(Duration::from_millis(5));
    }
    cnc.0.try_shutdown().unwrap();
    assert!(paused);
    let cycles = observations.cycles.load(Ordering::Relaxed);
    if stress {
        assert!(cycles >= 1_000_000, "only {cycles} cycles");
    }
    assert_eq!(observations.produced.load(Ordering::Acquire), rounds * 7);
    assert_eq!(observations.completed.load(Ordering::Acquire), rounds * 2);
    assert_eq!(observations.peaks.load(Ordering::Relaxed), rounds);
    assert_eq!(*observations.heap.lock().unwrap(), Some((0, 0, 0)));
    let producer = *observations.producer.lock().unwrap();
    let worker = *observations.worker.lock().unwrap();
    assert!(producer.is_some() && worker.is_some());
    assert_ne!(producer, worker);
}
