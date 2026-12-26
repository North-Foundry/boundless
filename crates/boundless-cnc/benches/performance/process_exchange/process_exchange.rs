//! Observe cruise exchanges of the public controller with a loopback device.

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
        allocations::{AllocationCounters, AllocationTracker, CountingAllocator},
        sample_adaptive_average_ns,
        sampling::duration_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_cnc::{
    Axis, Configuration, Controller, CycleScheduler, Limits, MotionConfig, SchedulingError,
    SchedulingStatus, StartInputs,
};
use boundless_runtime::Runtime;
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, MotionOperation,
    TraversalConfig, TraversalItem, TraversalPath, TraversalSequence,
    hal::{Channels, ProcessLayout, ProcessOutputs, Sample},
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

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const PERIOD: Duration = Duration::from_millis(1);
const TIMEOUT: Duration = Duration::from_secs(5);

struct Unpaced;

impl CycleScheduler for Unpaced {
    /**
     * Keep the inherited scheduling policy for virtual drives.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "unpaced",
            fallback: None,
        })
    }

    /**
     * Let the actor publish feedback without pacing logical time.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        std::thread::yield_now();
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
enum Motion {
    Planned,
    Reactive,
    Traversal,
}

impl Motion {
    /**
     * Prepare a single source with enough travel for the entire cruise window.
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

    /**
     * Traversal needs one demand sample even when all optional I/O is absent.
     */
    fn layout(self, size: usize) -> ProcessLayout {
        let outputs = Channels {
            numeric: size,
            integer: size,
            digital: size,
        };
        let inputs = Channels {
            numeric: size.max(usize::from(matches!(self, Self::Traversal))),
            ..outputs
        };
        ProcessLayout { inputs, outputs }
    }
}

#[derive(Default)]
struct Window {
    durations: Vec<f64>,
    heap: AllocationCounters,
}

/**
 * Arm only after the actor observes cruise. Setup, synchronization with the
 * caller and shutdown stay outside the measured worker interval.
 */
fn trial(motion: Motion, size: usize, ticks: usize, heap: bool) -> Window {
    let machine = Configuration {
        id: "exchange".into(),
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
    let layout = motion.layout(size);
    let mut image = ProcessOutputs::new(layout.outputs).unwrap();
    for index in 0..size {
        image.set_numeric(index, 1.).unwrap();
        image.set_integer(index, index as _).unwrap();
        image.set_digital(index, index % 2 == 0).unwrap();
    }
    let bus = VirtualBus::default()
        .with_layout(layout)
        .with_device(move |outputs, inputs| {
            for index in 0..size {
                inputs.set_numeric(index, Sample::Value(outputs.numeric(index)?))?;
                inputs.set_integer(index, Sample::Value(outputs.integer(index)?))?;
                inputs.set_digital(index, Sample::Value(outputs.digital(index)?))?;
            }
            if layout.inputs.numeric > size {
                inputs.set_numeric(0, Sample::Value(1.))?;
            }
            Ok(())
        });
    let enabled = Arc::new(AtomicBool::new(false));
    let active = enabled.clone();
    let (send, receive) = sync_channel(1);
    let mut window = Window {
        durations: Vec::with_capacity(ticks),
        ..Window::default()
    };
    let mut tracker = None;
    let mut remaining = ticks + 1;
    let cnc = Controller::builder(machine, bus, motion.configuration())
        .dialect(|names| Runtime::new(names, standard))
        .process_outputs(image)
        .scheduler(Unpaced)
        .cycle_timing(move |timing| {
            if remaining == 0 || !active.load(Ordering::Acquire) {
                return;
            }
            if remaining == ticks + 1 {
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
    if matches!(motion, Motion::Reactive) {
        cnc.start_with(StartInputs::reactive_velocity(1.)).unwrap();
    } else {
        cnc.start().unwrap();
    }
    let registry = cnc.registry();
    let cruising = || {
        (registry
            .read("/motion/axes/X/velocity")
            .unwrap()
            .as_f64()
            .unwrap()
            - 1.)
            .abs()
            < 1e-8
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
    let result = receive
        .recv_timeout(TIMEOUT)
        .expect("incomplete exchange window");
    assert!(cruising(), "{motion:?} left cruise");
    cnc.try_shutdown().unwrap();
    result
}
struct Benchmark;

impl ExternalBenchmark for Benchmark {
    /**
     * Describe the process exchange workload and available modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:process_exchange".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Report a complete measurement or a protocol failure.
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
 * Sample the steady worker exchanges using the shared measurement plan.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, String> {
    let plan = SamplingPlan::from_settings(&request.settings);

    let ticks = usize::try_from(request.settings.batch_size).map_err(|e| e.to_string())?;
    if plan.iterations != 1 || !(1..=4096).contains(&ticks) {
        return Err("expected one trial per observation and 1 to 4096 exchanges".into());
    }
    let mut metrics = Vec::new();
    for motion in [Motion::Planned, Motion::Reactive, Motion::Traversal] {
        for size in [0, 4, 256] {
            for &mode in &request.modes {
                let definition = |part: &str, unit| {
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
                    .with_parameter("layout", format!("{:?}", motion.layout(size)))
                    .with_parameter(
                        "device",
                        "typed loopback, numeric +1, integer index, digital even",
                    )
                    .with_parameter("scheduler", "unpaced yield")
                    .with_parameter("axis", "X 0..120 mm, cruise +1 mm/s")
                    .with_parameter("limits", "1,100,10000")
                    .with_parameter("period_ns", PERIOD.as_nanos().to_string())
                    .with_parameter("traversal_timeout_s", "125")
                    .with_parameter("ticks", ticks.to_string())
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
                        format!("{motion:?}_{size}_{part}").to_lowercase(),
                        format!("{motion:?} {size} {part}"),
                        unit,
                        MetricDirection::LowerIsBetter,
                        if timing {
                            MetricTolerance::default_timing()
                        } else {
                            MetricTolerance::exact()
                        },
                        if timing {
                            comparison
                        } else {
                            comparison.deterministic()
                        },
                    )
                    .map_err(|e| e.to_string())
                };
                match mode {
                    MetricMode::Latency => {
                        let mut samples = Vec::new();
                        let mut run = 0;
                        let evidence = sample_adaptive_average_ns(&plan, || {
                            let window = trial(motion, size, ticks, false);
                            if run % (plan.warmup_operations + plan.iterations)
                                >= plan.warmup_operations
                            {
                                samples.extend(window.durations);
                            }
                            run += 1;
                        })
                        .map_err(|e| e.to_string())?;
                        if !evidence.record.reached_minimum()
                            || samples.len() != ticks * evidence.samples.len()
                        {
                            return Err(format!("incomplete {motion:?} {size} window"));
                        }
                        metrics.push(
                            MetricValue::from_samples(
                                definition("trial", MetricUnit::Nanoseconds)?,
                                &evidence.samples,
                            )
                            .map_err(|e| e.to_string())?
                            .with_sampling(evidence.record),
                        );
                        metrics.push(
                            MetricValue::from_samples(
                                definition("cycle", MetricUnit::Nanoseconds)?,
                                &samples,
                            )
                            .map_err(|e| e.to_string())?,
                        );
                    }
                    MetricMode::Allocations => {
                        for _ in 0..plan.warmup_operations {
                            trial(motion, size, ticks, true);
                        }
                        let counts = trial(motion, size, ticks, true).heap;
                        if counts != AllocationCounters::default() {
                            return Err(format!("{motion:?} {size} worker heap: {counts:?}"));
                        }
                        for (part, count) in [
                            ("allocations", counts.allocation_count),
                            ("reallocations", counts.reallocation_count),
                            ("deallocations", counts.deallocation_count),
                        ] {
                            metrics.push(
                                MetricValue::from_value(
                                    definition(part, MetricUnit::Count)?,
                                    count as f64,
                                )
                                .map_err(|e| e.to_string())?,
                            );
                        }
                    }
                    _ => return Err(format!("unsupported mode {mode:?}")),
                }
            }
        }
    }
    Ok(metrics)
}

/**
 * Run the official protocol or verify the entire matrix without reporting timings.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else {
        for motion in [Motion::Planned, Motion::Reactive, Motion::Traversal] {
            for size in [0, 4, 256] {
                assert_eq!(
                    trial(motion, size, 256, true).heap,
                    AllocationCounters::default()
                );
                assert_eq!(trial(motion, size, 256, false).durations.len(), 256);
            }
        }
    }
}
