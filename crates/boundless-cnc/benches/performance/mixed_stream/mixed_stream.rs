//! Measure mixed operation ticks and settled handoffs.

extern crate boundless_runtime;
extern crate boundless_standard;

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{SamplingPlan, allocations::CountingAllocator, sample_adaptive_average_ns},
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
extern crate boundless_sdk;
extern crate boundless_sim;
use trial::{PAIRS, WINDOW, execute};
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct Benchmark;

impl ExternalBenchmark for Benchmark {
    /**
     * Describe the mixed workload and available modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:mixed_stream".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![
                MetricMode::Latency,
                MetricMode::Allocations,
                MetricMode::Memory,
            ],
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
 * Sample the selected exchanges using the shared measurement plan.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, String> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 {
        return Err("mixed operations requires one complete trial per observation".into());
    }

    let mut metrics = Vec::new();
    for &mode in &request.modes {
        let definition = |name: &str, unit| {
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
            .with_parameter("pairs", PAIRS.to_string())
            .with_parameter("memory_pairs", "1,4,16")
            .with_parameter("window", WINDOW.to_string())
            .with_parameter("pause_ms", "10")
            .with_parameter("period_ms", "10")
            .with_parameter("limits", "20,200,2000")
            .with_parameter(
                "path",
                "XY +X 10mm then 1mm increments F120, reactive +1 at 2mm/s",
            )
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
                let mut samples: [Vec<f64>; 6] = Default::default();
                let mut run = 0;
                let evidence = sample_adaptive_average_ns(&plan, || {
                    let record =
                        run % (plan.warmup_operations + plan.iterations) >= plan.warmup_operations;
                    run += 1;
                    let (trace, _) = execute(PAIRS, true);
                    if record {
                        samples[0].extend(trace.ticks);
                        samples[1].extend(trace.windows);
                        samples[2].extend(trace.transitions);
                        samples[3].push(trace.production);
                        samples[4].push(trace.build);
                        samples[5].push(trace.recovery);
                    }
                })
                .map_err(|error| error.to_string())?;
                if !evidence.record.reached_minimum() {
                    return Err("incomplete trials".into());
                }
                metrics.push(
                    MetricValue::from_samples(
                        definition("whole_trial", MetricUnit::Nanoseconds)?,
                        &evidence.samples,
                    )
                    .map_err(|error| error.to_string())?
                    .with_sampling(evidence.record),
                );
                for (name, values) in [
                    "tick",
                    "window_mean",
                    "transition_tick",
                    "operation_production",
                    "controller_build",
                    "recovery",
                ]
                .into_iter()
                .zip(samples)
                {
                    metrics.push(
                        MetricValue::from_samples(
                            definition(name, MetricUnit::Nanoseconds)?,
                            &values,
                        )
                        .map_err(|error| error.to_string())?,
                    );
                }
            }
            MetricMode::Memory => {
                for pairs in [1, 4, 16] {
                    for _ in 0..plan.warmup_operations {
                        execute(pairs, false);
                    }
                    let (_, peak) = execute(pairs, false);
                    metrics.push(
                        MetricValue::from_value(
                            definition(
                                &format!("setup_peak_{}_operations", pairs * 2),
                                MetricUnit::Bytes,
                            )?,
                            peak as f64,
                        )
                        .map_err(|error| error.to_string())?,
                    );
                }
            }
            MetricMode::Allocations => {
                for _ in 0..plan.warmup_operations {
                    execute(PAIRS, true);
                }
                let counters = execute(PAIRS, true).0.worker;
                for (name, value) in [
                    ("worker_requests", counters.allocation_count),
                    ("worker_reallocations", counters.reallocation_count),
                    ("worker_releases", counters.deallocation_count),
                ] {
                    metrics.push(
                        MetricValue::from_value(definition(name, MetricUnit::Count)?, value as f64)
                            .map_err(|error| error.to_string())?,
                    );
                }
            }
            _ => return Err(format!("unsupported mode {mode:?}")),
        }
    }
    Ok(metrics)
}

fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else {
        execute(PAIRS, true);
    }
}

mod trial {
    //! Public controller fixture with a suspended logical consumer.
    use boundless_benchmark::measurement::{
        allocations::{AllocationCounters, AllocationTracker, measure_operation_snapshot},
        sampling::{duration_ns, measure_once_ns},
    };
    use boundless_cnc::*;
    use boundless_sdk::{
        AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, MotionOperation,
        TraversalPath, hal::Sample,
    };
    use boundless_sim::VirtualBus;
    use std::sync::mpsc::{SyncSender as Sender, sync_channel as bounded};
    use std::{
        cell::Cell,
        thread,
        time::{Duration, Instant},
    };

    pub const PAIRS: usize = 4;
    pub const WINDOW: usize = 32;

    fn machine() -> Configuration {
        Configuration {
            id: "stream".into(),
            axes: ["X", "Y"]
                .map(|id| Axis {
                    id: id.into(),
                    initial: 0.,
                })
                .into(),
            limits: Limits {
                velocity: 20.,
                acceleration: 200.,
                jerk: 2000.,
                cycle: Duration::from_millis(10),
            },
        }
    }

    fn program(pairs: usize) -> impl ExactSizeIterator<Item = MotionOperation> {
        let axes = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let limit = AxisKinematicLimit::new(Some(5.), Some(50.), Some(50.), Some(500.)).unwrap();
        let limits = AxisKinematicLimits::new(axes.clone(), [limit; 2]).unwrap();
        (0..2 * pairs).map(move |entry| {
            let index = entry / 2;
            let start = 10. + 2. * index as f64;
            if entry % 2 == 0 {
                return MotionOperation::Planned(format!("G90 G01 X{start} Y0 F120"));
            }
            let path = LinearPath::new(
                axes.position([start, 0.]).unwrap(),
                axes.position([start + 1., 0.]).unwrap(),
            )
            .unwrap();
            MotionOperation::Reactive {
                path: TraversalPath::Line(path),
                limits: limits.clone(),
                channel: 0,
                max_advance_velocity: 2.,
                max_retract_velocity: 2.,
            }
        })
    }

    thread_local! {
     static POSITION:Cell<f64>=const {Cell::new(0.)};
    }

    struct Drives {
        inner: VirtualBus,
        tracker: Option<AllocationTracker>,
        counts: Sender<AllocationCounters>,
    }

    impl Bus for Drives {
        fn initialize(
            &mut self,
            axes: &[Axis],
            cycle: Duration,
            feedback: &mut [Feedback],
        ) -> Result<(), DriveFault> {
            self.inner.initialize(axes, cycle, feedback)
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
            POSITION.set(commands[0].position);
            inputs.set_numeric(0, Sample::Value(1.))?;
            Ok(())
        }
        fn shutdown(&mut self) {
            if let Some(tracker) = self.tracker.take() {
                let counts = tracker.snapshot().counters;
                drop(tracker);
                self.counts.try_send(counts).unwrap();
            }
            self.inner.shutdown();
        }
    }

    struct Scheduler {
        paused: bool,
    }

    thread_local! {
     static RESUME:Cell<Option<Instant>>=const {Cell::new(None)};
    }

    impl CycleScheduler for Scheduler {
        fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
            Ok(SchedulingStatus {
                policy: "mixed_stream",
                fallback: None,
            })
        }
        fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
            if !self.paused && POSITION.get() >= 1. {
                self.paused = true;
                thread::sleep(Duration::from_millis(10));

                RESUME.set(Some(Instant::now()));
            } else {
                thread::sleep(Duration::from_micros(20));
            }
            Ok(())
        }
    }

    #[derive(Default)]
    pub struct Trace {
        pub ticks: Vec<f64>,
        pub windows: Vec<f64>,
        pub transitions: Vec<f64>,
        pub recovery: f64,
        pub production: f64,
        pub build: f64,
        pub worker: AllocationCounters,
    }

    pub fn execute(pairs: usize, run: bool) -> (Trace, u64) {
        let (send, receive) = bounded(16384);
        let (counts, heap) = bounded(1);
        let bus = Drives {
            inner: VirtualBus::default().with_layout(ProcessLayout {
                inputs: Channels {
                    numeric: 4,
                    ..Default::default()
                },
                ..Default::default()
            }),
            tracker: None,
            counts,
        };
        let mut trace = Trace::default();
        let mut controller = None;
        let (_, memory) = measure_operation_snapshot(|| {
            let mut entries = Vec::new();
            trace.production = measure_once_ns(|| entries = program(pairs).collect()) as f64;
            let motion = MotionConfig::operations(entries, |_| true);
            let builder = Controller::builder(machine(), bus, motion)
                .dialect(|names| {
                    boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
                })
                .scheduler(Scheduler { paused: false })
                .cycle_timing(move |cycle| {
                    let position = POSITION.get();
                    if position > 0. && position < 9. + 2. * pairs as f64 - 1e-8 {
                        send.try_send((position, cycle, RESUME.take())).unwrap();
                    }
                });
            trace.build = measure_once_ns(|| controller = Some(builder.build().unwrap())) as f64;
        });
        let cnc = controller.unwrap();
        if run {
            cnc.start().unwrap();
            let deadline = Instant::now() + Duration::from_secs(10);
            loop {
                if let Some(status) = cnc.operation_status() {
                    assert_ne!(status.overall, Execution::Faulted, "{status:?}");
                    if status.overall == Execution::Completed {
                        assert_eq!(status.index, 2 * pairs - 1);
                        break;
                    }
                }
                assert!(Instant::now() < deadline, "mixed stream timeout");
                thread::sleep(Duration::from_micros(100));
            }
        }
        cnc.try_shutdown().unwrap();
        if run {
            trace.worker = heap.try_recv().unwrap();
            let mut boundary = 10.;
            let mut released = None;
            let mut previous = 0.;
            for (position, cycle, resume) in receive.try_iter() {
                let cost = duration_ns(cycle.finished - cycle.woke) as f64;
                trace.ticks.push(cost);
                if let Some(start) = resume {
                    released = Some(start);
                }
                if position > previous {
                    if let Some(start) = released.take() {
                        trace.recovery = duration_ns(cycle.finished - start) as f64;
                    }
                    previous = position;
                }
                if (position - boundary).abs() < 1e-8 {
                    trace.transitions.push(cost);
                } else if position > boundary {
                    boundary += 1.;
                }
            }
            assert!(trace.transitions.len() >= 2 * pairs - 1);
            assert!(trace.recovery > 0. && boundary == 9. + 2. * pairs as f64);
            trace.windows = trace
                .ticks
                .as_chunks::<WINDOW>()
                .0
                .iter()
                .map(|window| window.iter().sum::<f64>() / WINDOW as f64)
                .collect();
        }
        (trace, memory.peak_bytes)
    }
}
