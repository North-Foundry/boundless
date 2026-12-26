//! Measure one lazy planned span independently of controller admission.
extern crate boundless_standard;
use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{CountingAllocator, measure_operation_snapshot},
        sample_adaptive_average_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_runtime::{Limits, PlanningSession, Runtime};
use std::{hint::black_box, time::Duration};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct Benchmark;

impl ExternalBenchmark for Benchmark {
    /** Advertise separate deterministic and timed observations. */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-runtime:stream_producer".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Memory],
        }
    }

    /** Report only complete, verified runs. */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        match measure(request) {
            Ok(metrics) => {
                ExternalResult::passed(&self.identity(), metrics).expect("valid metrics")
            }
            Err(error) => ExternalResult::failed(&self.identity(), error),
        }
    }
}

/** Pull, compile, execute and drain one span without storing the trace. */
fn produce(runtime: &Runtime, count: usize) {
    let chunks = (0..count).map(|i| if i == 0 { "G91 G01 X1 F600" } else { "X1" }.to_owned());
    let limits = Limits {
        velocity: 20.,
        acceleration: 200.,
        jerk: 2000.,
        cycle: Duration::from_millis(10),
    };
    let mut end = 0.;
    PlanningSession::new()
        .run(
            runtime,
            chunks,
            &[0.],
            limits,
            || true,
            |point| {
                end = black_box(point[0]);
                true
            },
        )
        .unwrap();
    assert_eq!(end, count as f64);
}

/** Match the same geometry and cycle across several planner window counts. */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, String> {
    let plan = SamplingPlan::from_settings(&request.settings);
    let runtime = Runtime::new(&["X".into()], boundless_standard::dialects::standard)
        .map_err(|e| e.to_string())?;
    let mut metrics = Vec::new();
    for count in [64, 256, 1024] {
        for &mode in &request.modes {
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
            .with_parameter("chunks", count.to_string())
            .with_parameter("geometry", "incremental X1 F600 10ms 20/200/2000")
            .with_parameter("warmup", plan.warmup_operations.to_string())
            .with_parameter("iterations", plan.iterations.to_string())
            .with_parameter("min_samples", plan.min_samples.to_string())
            .with_parameter("max_samples", plan.max_samples.to_string())
            .with_parameter("target", plan.relative_sample_error.to_string())
            .with_parameter("budget", format!("{:?}", plan.budget));
            let name = format!("span_{count}_{}", mode.as_str());
            let definition = MetricDefinition::new(
                name.clone(),
                name,
                if mode.is_timing() {
                    MetricUnit::Nanoseconds
                } else {
                    MetricUnit::Bytes
                },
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
            .map_err(|e| e.to_string())?;
            metrics.push(match mode {
                MetricMode::Latency => {
                    let evidence = sample_adaptive_average_ns(&plan, || produce(&runtime, count))
                        .map_err(|e| e.to_string())?;
                    if !evidence.record.reached_minimum() {
                        return Err("incomplete sampling".into());
                    }
                    MetricValue::from_samples(definition, &evidence.samples)
                        .map_err(|e| e.to_string())?
                        .with_sampling(evidence.record)
                }
                MetricMode::Memory => {
                    for _ in 0..plan.warmup_operations {
                        produce(&runtime, count);
                    }
                    let (_, snapshot) = measure_operation_snapshot(|| produce(&runtime, count));
                    MetricValue::from_value(definition, snapshot.peak_bytes as f64)
                        .map_err(|e| e.to_string())?
                }
                _ => return Err("unsupported mode".into()),
            });
        }
    }
    Ok(metrics)
}

fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else {
        produce(
            &Runtime::new(&["X".into()], boundless_standard::dialects::standard).unwrap(),
            1024,
        );
    }
}
