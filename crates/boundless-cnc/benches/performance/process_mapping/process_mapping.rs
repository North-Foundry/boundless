//! Measure symbolic process mapping on the public CNC worker.

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{AllocationCounters, AllocationTracker, CountingAllocator},
        sample_adaptive_average_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricSummary, MetricTolerance, MetricUnit, MetricValue,
    },
};

extern crate boundless_runtime;
extern crate boundless_sdk;
extern crate boundless_sim;
extern crate boundless_standard;

use boundless_benchmark::measurement::sampling::{duration_ns, measure_once_ns};
use boundless_cnc::{
    Axis, Configuration, Controller, CycleScheduler, Limits, MotionConfig, SchedulingError,
    SchedulingStatus,
};
use boundless_runtime::Runtime;
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, MotionOperation,
    TraversalConfig, TraversalItem, TraversalPath, TraversalSequence,
    hal::{ProcessLayout, ProcessOutputs, Sample},
    process::ProcessMapping,
    state::{Access, Component, Registry, StateDefinition, StateLifetime, StateSchema},
};
use boundless_sim::VirtualBus;
use boundless_standard::dialects::standard;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc::sync_channel,
    },
    time::{Duration, Instant},
};

pub const PERIOD: Duration = Duration::from_millis(1);
pub const WINDOW: usize = 256;
const MARKER: f64 = -1.;
const TIMEOUT: Duration = Duration::from_secs(5);

struct Unpaced;

impl CycleScheduler for Unpaced {
    /**
     * Report the unpaced virtual scheduling policy.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "unpaced",
            fallback: None,
        })
    }

    /**
     * Yield between logical cycles.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        std::thread::yield_now();
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Motion {
    Planned,
    Reactive,
    Traversal,
}

impl Motion {
    /**
     * Prepare a source with enough travel for the complete cruise window.
     */
    fn configuration(self) -> MotionConfig<'static> {
        match self {
            Self::Planned => MotionConfig::operations(
                vec![MotionOperation::Planned("G90 G01 X120 F60".into())],
                |_| true,
            ),
            Self::Reactive => MotionConfig::Reactive { axis: 0 },
            Self::Traversal => {
                let axes = AxisSpace::builder().linear("X").build().unwrap();
                let line =
                    LinearPath::new(axes.position([0.]).unwrap(), axes.position([120.]).unwrap())
                        .unwrap();
                let limit = AxisKinematicLimit::new(Some(1.), Some(100.), Some(100.), Some(10000.))
                    .unwrap();
                let limits = AxisKinematicLimits::new(axes, [limit]).unwrap();
                let item = TraversalItem {
                    path: TraversalPath::Line(line),
                    config: TraversalConfig {
                        periodic: None,
                        channel: 0,
                        max_duration: Duration::from_secs(125),
                        max_advance_velocity: 1.,
                        max_retract_velocity: 1.,
                        return_velocity: 1.,
                    },
                };
                MotionConfig::traversals(TraversalSequence { items: vec![item] }, limits, |_| true)
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Size {
    pub inputs: usize,
    pub outputs: usize,
}

pub const SIZES: [Size; 2] = [
    Size {
        inputs: 2,
        outputs: 1,
    },
    Size {
        inputs: 128,
        outputs: 64,
    },
];

#[derive(Default)]
pub struct Window {
    pub durations: Vec<f64>,
    pub heap: AllocationCounters,
    pub publication_ns: Option<f64>,
}

/**
 * Construct the symbolic mapping and loopback device outside the measured window.
 */
fn fixture(
    size: Size,
    mapped: bool,
) -> (
    VirtualBus,
    ProcessOutputs,
    Option<ProcessMapping>,
    Option<Registry>,
    Arc<AtomicBool>,
) {
    let mut layout = ProcessLayout::builder();
    let inputs: Vec<_> = (0..size.inputs)
        .map(|index| layout.input::<f64>(&format!("input_{index}")).unwrap())
        .collect();
    let outputs: Vec<_> = (0..size.outputs)
        .map(|index| layout.output::<f64>(&format!("output_{index}")).unwrap())
        .collect();
    let layout = layout.build().unwrap();
    let mut image = ProcessOutputs::new(layout.layout().outputs).unwrap();
    for output in &outputs {
        output.set(&mut image, 1. + output.index() as f64).unwrap();
    }

    let mapping = if mapped {
        let registry = Registry::new();
        let authority = registry.authority();
        let mut component = Component::default();
        for index in 0..size.inputs {
            let path = format!("/bench/input_{index}");
            component.declare(
                StateDefinition::<f64>::uninitialized(&path)
                    .lifetime(StateLifetime::ProcessInput)
                    .external_access(Access::ReadWrite)
                    .allow_write(&authority),
            );
            component.require_write::<f64>(&path);
        }
        for index in 0..size.outputs {
            let path = format!("/bench/output_{index}");
            component.declare(
                StateDefinition::new(&path, 1. + index as f64)
                    .lifetime(StateLifetime::Configuration)
                    .external_access(Access::ReadOnly)
                    .allow_read(&authority)
                    .allow_write(&authority),
            );
            component.require_read_write::<f64>(&path);
        }
        let mut schema = StateSchema::default();
        let id = schema.add(&authority, component);
        let linked = registry.link(schema).unwrap();
        let bindings = linked.bindings(id).unwrap().clone();
        let mut mapping = ProcessMapping::builder(registry.clone(), bindings);
        for (index, input) in inputs.iter().enumerate() {
            mapping = mapping.input(format!("/bench/input_{index}"), *input);
        }
        for (index, output) in outputs.iter().enumerate() {
            mapping = mapping.output(format!("/bench/output_{index}"), *output);
        }
        Some((mapping.build().unwrap(), registry))
    } else {
        None
    };
    let signal = Arc::new(AtomicBool::new(false));
    let device_signal = signal.clone();
    let bus = VirtualBus::default().with_channels(layout).with_device(
        move |output_image, input_image| {
            let marker = device_signal.load(Ordering::Acquire);
            for (index, input) in inputs.iter().enumerate() {
                let value = if marker && index == inputs.len() - 1 {
                    MARKER
                } else {
                    outputs[index % outputs.len()].get(output_image)?
                };
                input.set(input_image, Sample::Value(value))?;
            }
            Ok(())
        },
    );
    let (mapping, registry) = match mapping {
        Some((mapping, registry)) => (Some(mapping), Some(registry)),
        None => (None, None),
    };
    (bus, image, mapping, registry, signal)
}

/**
 * Observe 256 worker cycles at cruise; check registry publication after the window.
 */
pub fn trial(motion: Motion, size: Size, mapped: bool, heap: bool) -> Window {
    let machine = Configuration {
        id: "mapping".into(),
        axes: vec![Axis {
            id: "X".into(),
            initial: 0.,
        }],
        limits: Limits {
            velocity: 1.,
            acceleration: 100.,
            jerk: 10000.,
            cycle: PERIOD,
        },
    };
    let (bus, image, mapping, mapped_registry, signal) = fixture(size, mapped);
    let enabled = Arc::new(AtomicBool::new(false));
    let active = enabled.clone();
    let (send, receive) = sync_channel(1);
    let mut window = Window {
        durations: Vec::with_capacity(WINDOW),
        ..Window::default()
    };
    let mut tracker = None;
    let mut remaining = WINDOW + 1;
    let mut builder = Controller::builder(machine, bus, motion.configuration())
        .dialect(|names| Runtime::new(names, standard))
        .process_outputs(image)
        .scheduler(Unpaced);
    if matches!(motion, Motion::Reactive) {
        builder = builder.process_velocity(0);
    }
    if let Some(mapping) = mapping {
        builder = builder.process_mapping(mapping);
    }
    let cnc = builder
        .cycle_timing(move |timing| {
            if remaining == 0 || !active.load(Ordering::Acquire) {
                return;
            }
            if remaining == WINDOW + 1 {
                if heap {
                    tracker = Some(AllocationTracker::start());
                }
            } else if !heap {
                window
                    .durations
                    .push(duration_ns(timing.finished - timing.woke) as f64);
            }
            remaining -= 1;
            if remaining == 0 {
                if let Some(tracking) = tracker.take() {
                    window.heap = tracking.snapshot().counters;
                }
                send.try_send(std::mem::take(&mut window)).unwrap();
            }
        })
        .build()
        .unwrap();
    cnc.start().unwrap();
    let registry = cnc.registry();
    let cruising = || {
        registry
            .read("/motion/axes/X/velocity")
            .unwrap()
            .as_f64()
            .unwrap()
            >= 1. - 1e-8
    };
    let deadline = Instant::now() + TIMEOUT;
    while !cruising() {
        assert!(
            Instant::now() < deadline,
            "{motion:?} failed to reach cruise"
        );
        std::thread::yield_now();
    }
    enabled.store(true, Ordering::Release);
    let mut result = receive
        .recv_timeout(TIMEOUT)
        .expect("incomplete mapping window");
    assert!(cruising(), "{motion:?} left cruise");
    if let Some(registry) = mapped_registry {
        let deadline = Instant::now() + TIMEOUT;
        for index in 0..size.inputs {
            let path = format!("/bench/input_{index}");
            let expected = 1. + (index % size.outputs) as f64;
            while registry.read(&path).ok().and_then(|value| value.as_f64()) != Some(expected) {
                assert!(Instant::now() < deadline, "input {path} was not published");
                std::thread::yield_now();
            }
        }
        if !heap {
            // Channel zero remains at cruise; only the last input carries the marker.
            let path = format!("/bench/input_{}", size.inputs - 1);
            let deadline = Instant::now() + TIMEOUT;
            let mut observed = false;
            let elapsed = measure_once_ns(|| {
                signal.store(true, Ordering::Release);
                while Instant::now() < deadline {
                    if registry.read(&path).ok().and_then(|value| value.as_f64()) == Some(MARKER) {
                        observed = true;
                        break;
                    }
                    std::thread::yield_now();
                }
            });
            assert!(observed, "publication marker timed out for {path}");
            result.publication_ns = Some(elapsed as f64);
        }
    }
    cnc.try_shutdown().unwrap();
    result
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct Benchmark;

impl ExternalBenchmark for Benchmark {
    /**
     * Describe the mapping workload and supported measurement modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:process_mapping".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Return the measured matrix or the first failed invariant.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        match measure(request) {
            Ok(metrics) => {
                ExternalResult::passed(&self.identity(), metrics).expect("valid metrics")
            }
            Err(error) => ExternalResult::failed(&self.identity(), error),
        }
    }
}

/**
 * Describe each metric with the complete loopback and sampling configuration.
 */
fn definition(
    request: &ExternalRequest,
    motion: Motion,
    size: Size,
    mapped: bool,
    mode: MetricMode,
    part: &str,
) -> Result<MetricDefinition, String> {
    let plan = SamplingPlan::from_settings(&request.settings);
    let timing = mode == MetricMode::Latency;
    let comparison = MetricComparability::new(
        &request.benchmark_id,
        request.benchmark_version,
        request.implementation_version,
        MEASUREMENT_METHODOLOGY_VERSION,
        mode,
        if timing {
            MetricAggregation::Median
        } else {
            MetricAggregation::Single
        },
    )
    .with_parameter("motion", format!("{motion:?}"))
    .with_parameter("mapped", mapped.to_string())
    .with_parameter("numeric_inputs", size.inputs.to_string())
    .with_parameter("numeric_outputs", size.outputs.to_string())
    .with_parameter(
        "device",
        "input i receives output i modulo output count; value 1 + index",
    )
    .with_parameter(
        "publication",
        "last input marker to registry read after window; timeout 5 s",
    )
    .with_parameter("scheduler", "unpaced yield")
    .with_parameter("axis", "X 0..120 mm, cruise +1 mm/s")
    .with_parameter("limits", "1,100,10000")
    .with_parameter("period_ns", PERIOD.as_nanos().to_string())
    .with_parameter("window_cycles", WINDOW.to_string())
    .with_parameter("warmup", plan.warmup_operations.to_string())
    .with_parameter("iterations", plan.iterations.to_string())
    .with_parameter("min_samples", plan.min_samples.to_string())
    .with_parameter("max_samples", plan.max_samples.to_string())
    .with_parameter("budget_ns", plan.budget.as_nanos().to_string())
    .with_parameter(
        "relative_sample_error",
        plan.relative_sample_error.to_string(),
    );
    let comparison = if timing {
        comparison
    } else {
        comparison.deterministic()
    };
    MetricDefinition::new(
        format!(
            "{motion:?}_{}_{}_{mapped}_{part}",
            size.inputs, size.outputs
        )
        .to_lowercase(),
        format!(
            "{motion:?} {} inputs {} outputs mapped={mapped} {part}",
            size.inputs, size.outputs
        ),
        if timing {
            MetricUnit::Nanoseconds
        } else {
            MetricUnit::Count
        },
        MetricDirection::LowerIsBetter,
        if timing {
            MetricTolerance::default_timing()
        } else {
            MetricTolerance::exact()
        },
        comparison,
    )
    .map_err(|error| error.to_string())
}

/**
 * Measure whole trials adaptively and retain every worker latency and window mean.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, String> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 || request.settings.batch_size != WINDOW as u64 {
        return Err("expected one trial per observation and a 256-cycle window".into());
    }
    let mut metrics = Vec::new();
    for motion in [Motion::Planned, Motion::Reactive, Motion::Traversal] {
        for size in SIZES {
            for mapped in [false, true] {
                for &mode in &request.modes {
                    let define = |part| definition(request, motion, size, mapped, mode, part);
                    match mode {
                        MetricMode::Latency => {
                            let mut individual = Vec::new();
                            let mut publication = Vec::new();
                            let mut run = 0_u64;
                            let evidence = sample_adaptive_average_ns(&plan, || {
                                let window = trial(motion, size, mapped, false);
                                if run % (plan.warmup_operations + plan.iterations)
                                    >= plan.warmup_operations
                                {
                                    assert_eq!(window.durations.len(), WINDOW);
                                    if mapped {
                                        publication.push(
                                            window.publication_ns.expect("mapped publication"),
                                        );
                                    }
                                    individual.extend(window.durations);
                                }
                                run += 1;
                            })
                            .map_err(|error| error.to_string())?;
                            if !evidence.record.reached_minimum() {
                                return Err(format!(
                                    "incomplete {motion:?} {size:?} mapped={mapped}: {:?}",
                                    evidence.record
                                ));
                            }
                            let means: Vec<_> = individual
                                .as_chunks::<WINDOW>()
                                .0
                                .iter()
                                .map(|cycles| {
                                    MetricSummary::from_samples(cycles, MetricAggregation::Mean)
                                        .expect("valid window")
                                        .mean
                                })
                                .collect();
                            if means.len() != evidence.samples.len() {
                                return Err("trial count mismatch".into());
                            }
                            metrics.push(
                                MetricValue::from_samples(define("trial")?, &evidence.samples)
                                    .map_err(|error| error.to_string())?
                                    .with_sampling(evidence.record),
                            );
                            metrics.push(
                                MetricValue::from_samples(define("worker_cycle")?, &individual)
                                    .map_err(|error| error.to_string())?,
                            );
                            metrics.push(
                                MetricValue::from_samples(define("worker_window_mean")?, &means)
                                    .map_err(|error| error.to_string())?,
                            );
                            if mapped {
                                metrics.push(
                                    MetricValue::from_samples(
                                        define("state_publication")?,
                                        &publication,
                                    )
                                    .map_err(|error| error.to_string())?,
                                );
                            }
                        }
                        MetricMode::Allocations => {
                            for _ in 0..plan.warmup_operations {
                                trial(motion, size, mapped, true);
                            }
                            let counts = trial(motion, size, mapped, true).heap;
                            if counts != AllocationCounters::default() {
                                return Err(format!(
                                    "{motion:?} {size:?} mapped={mapped} worker heap: {counts:?}"
                                ));
                            }
                            for (part, count) in [
                                ("allocations", counts.allocation_count),
                                ("reallocations", counts.reallocation_count),
                                ("deallocations", counts.deallocation_count),
                            ] {
                                metrics.push(
                                    MetricValue::from_value(define(part)?, count as f64)
                                        .map_err(|error| error.to_string())?,
                                );
                            }
                        }
                        _ => return Err(format!("unsupported mode {mode:?}")),
                    }
                }
            }
        }
    }
    Ok(metrics)
}

/**
 * Run under the benchmark protocol; direct invocation explains the entry point.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else {
        println!("Run process_mapping through boundless-benchmark.");
    }
}
