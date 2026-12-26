//! Measure ordered executable instructions through the public controller.

extern crate boundless_runtime;
extern crate boundless_sdk;
extern crate boundless_sim;
extern crate boundless_standard;

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{AllocationTracker, CountingAllocator},
        sample_adaptive_average_ns,
        sampling::{duration_ns, measure_once_ns},
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_cnc::{
    Axis, Bus, Configuration, Controller, DriveFault, Execution, Feedback, Limits, MotionConfig,
    ProcessInputs, ProcessLayout, ProcessOutputs, Setpoint,
};
use boundless_runtime::{InstructionContext, Runtime};
use boundless_sdk::{
    MotionOperation, OperationStream,
    executable::{
        ExecutableInstruction, ExecutionContext, ExecutionError, InstructionCompletion,
        PlanningPolicy,
    },
    gcode::{Arguments, Instruction, InstructionDefinition, InstructionError, SchemaError},
    process::ProcessMapping,
    state::{Access, Component, StateDefinition, StateLifetime},
};
use boundless_sim::VirtualBus;
use boundless_standard::dialects::standard;
use std::{
    future::{Future, poll_fn},
    sync::{
        OnceLock,
        atomic::{AtomicU64, Ordering},
        mpsc::sync_channel,
    },
    thread,
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const OUTPUT: &str = "/benchmark/output";
const WINDOW: usize = 32;
const SOURCE: &str = "G90\nG01 X0.05 F600\nM42\nG01 X0.1 F600";
static EPOCH: OnceLock<Instant> = OnceLock::new();
static DISPATCH: AtomicU64 = AtomicU64::new(0);
static FIRST_POLL: AtomicU64 = AtomicU64::new(0);
static WRITE_START: AtomicU64 = AtomicU64::new(0);
static WRITE_POLL: AtomicU64 = AtomicU64::new(0);
static TRANSMITTED: AtomicU64 = AtomicU64::new(0);
static SYNCHRONIZED: AtomicU64 = AtomicU64::new(0);
static COMPLETE: AtomicU64 = AtomicU64::new(0);
static PHASE: AtomicU64 = AtomicU64::new(0);
static PRODUCER_PEAK: AtomicU64 = AtomicU64::new(0);

fn now() -> u64 {
    duration_ns(EPOCH.get_or_init(Instant::now).elapsed()).max(1)
}

struct Handler(InstructionDefinition);

impl Instruction<InstructionContext> for Handler {
    fn definition(&self) -> &InstructionDefinition {
        &self.0
    }

    fn executable(&self) -> bool {
        true
    }

    fn declare_states(&self, component: &mut Component) {
        component.require_write::<bool>(OUTPUT);
    }

    fn execute(&self, _: &Arguments, ctx: &mut InstructionContext) -> Result<(), InstructionError> {
        ctx.defer(Task)
    }
}

struct Task;

impl ExecutableInstruction for Task {
    fn planning(&self) -> PlanningPolicy {
        PlanningPolicy::Continue
    }

    fn execute(
        self,
        ctx: ExecutionContext,
    ) -> impl Future<Output = Result<InstructionCompletion, ExecutionError>> + Send + 'static {
        DISPATCH.store(now(), Ordering::Release);
        async move {
            FIRST_POLL.store(now(), Ordering::Release);
            PHASE.store(1, Ordering::Release);
            WRITE_START.store(now(), Ordering::Release);
            let mut write = Box::pin(ctx.write_transmitted(OUTPUT, true));
            let mut first = true;
            poll_fn(|cx| {
                let start = Instant::now();
                let result = write.as_mut().poll(cx);
                if first {
                    WRITE_POLL.store(duration_ns(start.elapsed()), Ordering::Release);
                    first = false;
                }
                result
            })
            .await?;
            SYNCHRONIZED.store(now(), Ordering::Release);
            drop(write);
            COMPLETE.store(now(), Ordering::Release);
            PHASE.store(2, Ordering::Release);
            ctx.complete()
        }
    }
}

// Tracking starts on the producer's first pull and ends when its source is
// dropped on that same thread. This includes planner work while the source lives.
struct Source {
    remaining: bool,
    track: bool,
    tracker: Option<AllocationTracker>,
}

impl Iterator for Source {
    type Item = MotionOperation;

    fn next(&mut self) -> Option<Self::Item> {
        if self.track && self.tracker.is_none() {
            self.tracker = Some(AllocationTracker::start());
        }
        std::mem::take(&mut self.remaining).then(|| MotionOperation::Planned(SOURCE.into()))
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = usize::from(self.remaining);
        (n, Some(n))
    }
}

impl ExactSizeIterator for Source {}

impl Drop for Source {
    fn drop(&mut self) {
        if let Some(tracker) = self.tracker.take() {
            PRODUCER_PEAK.store(tracker.snapshot().peak_bytes, Ordering::Release);
        }
    }
}

struct Drives(VirtualBus);

impl Bus for Drives {
    fn channel_layout(&self) -> Option<&boundless_sdk::hal::ChannelLayout> {
        self.0.channel_layout()
    }

    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.0.initialize(axes, cycle, feedback)
    }

    fn layout(&self) -> ProcessLayout {
        self.0.layout()
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.0.exchange(commands, outputs, feedback, inputs)?;
        if outputs.digital(0)? && TRANSMITTED.load(Ordering::Acquire) == 0 {
            TRANSMITTED.store(now(), Ordering::Release);
        }
        Ok(())
    }

    fn shutdown(&mut self) {
        self.0.shutdown();
    }
}

#[derive(Default)]
struct Trace {
    ticks: Vec<f64>,
    windows: Vec<f64>,
    transitions: Vec<f64>,
    dispatch: f64,
    publish_poll: f64,
    transmission: f64,
    synchronization: f64,
    completion: f64,
    reclamation: f64,
    producer_peak: u64,
}

fn elapsed(end: u64, start: u64) -> f64 {
    assert!(
        start != 0 && end >= start,
        "invalid timestamps {start}..{end}"
    );
    (end - start) as f64
}

fn trial(memory: bool) -> Trace {
    for stamp in [
        &DISPATCH,
        &FIRST_POLL,
        &WRITE_START,
        &WRITE_POLL,
        &TRANSMITTED,
        &SYNCHRONIZED,
        &COMPLETE,
        &PHASE,
        &PRODUCER_PEAK,
    ] {
        stamp.store(0, Ordering::Release);
    }
    let names = ["X".into()];
    let mut setup = Runtime::builder(&names, |axes| -> Result<_, SchemaError> {
        standard(axes)?
            .into_builder()
            .instruction(Handler(InstructionDefinition::builder("M42").build()?))
            .build()
    })
    .unwrap();
    setup.allow_write("M42", OUTPUT).unwrap();
    let owner = setup.authority();
    let mut component = Component::default();
    component.declare(
        StateDefinition::new(OUTPUT, false)
            .lifetime(StateLifetime::Runtime)
            .allow_read(&owner)
            .external_access(Access::ReadOnly),
    );
    component.require_read::<bool>(OUTPUT);
    let id = setup.add_component(&owner, component);
    let runtime = setup.link().unwrap();
    let mut layout = ProcessLayout::builder();
    let output = layout.output::<bool>("output").unwrap();
    let layout = layout.build().unwrap();
    let mapping =
        ProcessMapping::builder(runtime.registry(), runtime.bindings(id).unwrap().clone())
            .output(OUTPUT, output)
            .build()
            .unwrap();
    let motion = MotionConfig::stream(
        OperationStream::new(
            Source {
                remaining: true,
                track: memory,
                tracker: None,
            },
            0,
        ),
        |_| true,
    )
    .queue_capacity(1);
    let config = Configuration {
        id: "executable-benchmark".into(),
        axes: vec![Axis {
            id: "X".into(),
            initial: 0.,
        }],
        limits: Limits {
            velocity: 20.,
            acceleration: 200.,
            jerk: 2000.,
            cycle: Duration::from_millis(1),
        },
    };
    let (send, receive) = sync_channel(65536);
    let cnc = Controller::builder(
        config,
        Drives(VirtualBus::default().with_channels(layout)),
        motion,
    )
    .dialect(move |_| Ok(runtime))
    .process_mapping(mapping)
    .cycle_timing(move |cycle| {
        let phase = PHASE.load(Ordering::Acquire);
        send.try_send((duration_ns(cycle.finished - cycle.woke), phase, now()))
            .unwrap();
    })
    .build()
    .unwrap();
    cnc.start().unwrap();
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        if let Some(status) = cnc.operation_status() {
            assert_ne!(status.overall, Execution::Faulted, "{status:?}");
            if status.overall == Execution::Completed {
                break;
            }
        }
        assert!(Instant::now() < deadline, "executable benchmark timeout");
        thread::sleep(Duration::from_micros(100));
    }
    let shutdown = measure_once_ns(|| cnc.try_shutdown().unwrap()) as f64;
    let load = |stamp: &AtomicU64| stamp.load(Ordering::Acquire);
    let mut trace = Trace {
        dispatch: elapsed(load(&FIRST_POLL), load(&DISPATCH)),
        publish_poll: load(&WRITE_POLL) as f64,
        transmission: elapsed(load(&TRANSMITTED), load(&WRITE_START)),
        synchronization: elapsed(load(&SYNCHRONIZED), load(&TRANSMITTED)),
        reclamation: shutdown,
        producer_peak: load(&PRODUCER_PEAK),
        ..Default::default()
    };
    let mut phase = 0;
    for (tick, next, timestamp) in receive.try_iter() {
        let tick = tick as f64;
        trace.ticks.push(tick);
        if next != phase {
            trace.transitions.push(tick);
            phase = next;
        }
        if next == 2 && trace.completion == 0. {
            trace.completion = elapsed(timestamp, load(&COMPLETE));
        }
    }
    assert!(trace.completion > 0. && !trace.transitions.is_empty());
    trace.windows = trace
        .ticks
        .as_chunks::<WINDOW>()
        .0
        .iter()
        .map(|w| w.iter().sum::<f64>() / WINDOW as f64)
        .collect();
    trace
}

struct Benchmark;

impl ExternalBenchmark for Benchmark {
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:executable".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Memory],
        }
    }

    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        match measure(request) {
            Ok(metrics) => {
                ExternalResult::passed(&self.identity(), metrics).expect("valid metrics")
            }
            Err(error) => ExternalResult::failed(&self.identity(), error),
        }
    }
}

fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, String> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 {
        return Err("executable requires one complete trial per observation".into());
    }
    let mut metrics = Vec::new();
    for &mode in &request.modes {
        let define = |name: &str, unit| {
            let comparison = MetricComparability::new(
                &request.benchmark_id,
                request.benchmark_version,
                request.implementation_version,
                MEASUREMENT_METHODOLOGY_VERSION,
                mode,
                if mode.is_timing() {
                    MetricAggregation::Median
                } else {
                    MetricAggregation::Single
                },
            )
            .with_parameter("source", SOURCE)
            .with_parameter("queue_capacity", "1")
            .with_parameter("cycle_ns", "1000000")
            .with_parameter("window", WINDOW.to_string())
            .with_parameter("warmup", plan.warmup_operations.to_string())
            .with_parameter("iterations", plan.iterations.to_string())
            .with_parameter("min_samples", plan.min_samples.to_string())
            .with_parameter("max_samples", plan.max_samples.to_string())
            .with_parameter("budget_ns", plan.budget.as_nanos().to_string())
            .with_parameter(
                "relative_sample_error",
                plan.relative_sample_error.to_string(),
            );
            MetricDefinition::new(
                format!("{name}_{}", mode.as_str()),
                name,
                unit,
                MetricDirection::LowerIsBetter,
                if mode.is_timing() {
                    MetricTolerance::default_timing()
                } else {
                    MetricTolerance::exact()
                },
                if mode.is_timing() {
                    comparison
                } else {
                    comparison.deterministic()
                },
            )
            .map_err(|error| error.to_string())
        };
        match mode {
            MetricMode::Latency => {
                let mut samples: [Vec<f64>; 9] = Default::default();
                let mut run = 0;
                let evidence = sample_adaptive_average_ns(&plan, || {
                    let record =
                        run % (plan.warmup_operations + plan.iterations) >= plan.warmup_operations;
                    run += 1;
                    let trace = trial(false);
                    if record {
                        samples[0].extend(trace.ticks);
                        samples[1].extend(trace.windows);
                        samples[2].extend(trace.transitions);
                        for (slot, value) in samples[3..].iter_mut().zip([
                            trace.dispatch,
                            trace.publish_poll,
                            trace.transmission,
                            trace.synchronization,
                            trace.completion,
                            trace.reclamation,
                        ]) {
                            slot.push(value);
                        }
                    }
                })
                .map_err(|error| error.to_string())?;
                if !evidence.record.reached_minimum() {
                    return Err("incomplete executable trials".into());
                }
                metrics.push(
                    MetricValue::from_samples(
                        define("whole_trial", MetricUnit::Nanoseconds)?,
                        &evidence.samples,
                    )
                    .map_err(|e| e.to_string())?
                    .with_sampling(evidence.record),
                );
                for (name, values) in [
                    "worker_tick",
                    "worker_window_mean",
                    "transition_tick",
                    "dispatch_to_first_poll",
                    "publication_first_poll",
                    "write_to_hal_exchange",
                    "hal_to_synchronization",
                    "completion_to_cycle",
                    "shutdown_reclamation",
                ]
                .into_iter()
                .zip(samples)
                {
                    metrics.push(
                        MetricValue::from_samples(define(name, MetricUnit::Nanoseconds)?, &values)
                            .map_err(|e| e.to_string())?,
                    );
                }
            }
            MetricMode::Memory => {
                for _ in 0..plan.warmup_operations {
                    trial(true);
                }
                let peak = trial(true).producer_peak;
                if peak == 0 {
                    return Err("producer tracking did not run".into());
                }
                metrics.push(
                    MetricValue::from_value(
                        define("producer_source_lifetime_peak", MetricUnit::Bytes)?,
                        peak as f64,
                    )
                    .map_err(|e| e.to_string())?,
                );
            }
            _ => return Err(format!("unsupported mode {mode:?}")),
        }
    }
    Ok(metrics)
}

fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else if std::env::args().any(|arg| arg == "--smoke") {
        let trace = trial(true);
        assert!(trace.producer_peak > 0 && !trace.ticks.is_empty());
        println!("Executable workload completed.");
    } else {
        println!("Run executable through boundless-benchmark.");
    }
}
