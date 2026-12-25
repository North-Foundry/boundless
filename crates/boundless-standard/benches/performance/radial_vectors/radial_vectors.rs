//! Geometry preparation costs for independent radial vectors. No worker is run.

use std::{error::Error, hint::black_box};

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{CountingAllocator, measure_operation_snapshot},
        sample_adaptive_prepared_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_standard::edm::{
    AxisSpace, RadialDirection, RadialVectorConfig, generate_radial_vectors,
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const COUNTS: [usize; 4] = [8, 32, 128, 1_024];

struct RadialVectorsBenchmark;

impl ExternalBenchmark for RadialVectorsBenchmark {
    /**
     * Declare the benchmark identity and supported measurement modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-standard:radial_vectors".into(),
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
     * Return the prepared metrics through the common benchmark protocol.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match measure(request) {
            Ok(metrics) => ExternalResult::passed(&identity, metrics).expect("valid metrics"),
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

/**
 * Prepare a translated XYZ cone independently of the timed interval.
 */
fn configuration(count: usize) -> RadialVectorConfig {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    RadialVectorConfig {
        origin: space.position([1., 2., 3.]).unwrap(),
        plane: [0, 1],
        axial_axis: Some(2),
        axial_offset: -10.,
        radius: 5.,
        count,
        phase: 0.125,
        direction: RadialDirection::Counterclockwise,
    }
}

/**
 * Record the geometry and sampling scenario for comparison.
 */
fn comparison(
    request: &ExternalRequest,
    count: usize,
    mode: MetricMode,
    aggregation: MetricAggregation,
) -> MetricComparability {
    MetricComparability::new(
        &request.benchmark_id,
        request.benchmark_version,
        request.implementation_version,
        MEASUREMENT_METHODOLOGY_VERSION,
        mode,
        aggregation,
    )
    .with_parameter("vector_count", count.to_string())
    .with_parameter("axes", "XYZ_linear")
    .with_parameter("origin", "1,2,3")
    .with_parameter("plane", "0,1")
    .with_parameter("axial_axis", "2")
    .with_parameter("axial_offset", "-10")
    .with_parameter("radius", "5")
    .with_parameter("phase", "0.125")
    .with_parameter("direction", "counterclockwise")
}

/**
 * Time preparation and measure allocation activity in separate passes.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    let mut metrics = Vec::new();
    for count in COUNTS {
        let config = configuration(count);
        // Preflight and release the result outside every measurement.
        let paths = generate_radial_vectors(&config)?;
        assert_eq!(paths.len(), count);
        drop(paths);

        if request.modes.contains(&MetricMode::Latency) {
            // Each slot starts empty. The output remains alive until the sampler
            // drops the slot after stopping its clock.
            let samples = sample_adaptive_prepared_ns(
                &plan,
                || None,
                |slot| {
                    *slot = Some(black_box(
                        generate_radial_vectors(black_box(&config)).unwrap(),
                    ));
                },
            )?;
            if !samples.record.reached_minimum() {
                return Err(format!("{count} vectors: sampling budget exhausted").into());
            }
            let cmp = comparison(
                request,
                count,
                MetricMode::Latency,
                MetricAggregation::Median,
            )
            .with_parameter("warmup", plan.warmup_operations.to_string())
            .with_parameter("iterations", plan.iterations.to_string())
            .with_parameter("repetitions", plan.min_samples.to_string())
            .with_parameter("max_samples", plan.max_samples.to_string())
            .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
            .with_parameter(
                "relative_sample_error",
                plan.relative_sample_error.to_string(),
            );
            for (suffix, label, divisor) in [
                ("generation", "Generation", 1.),
                ("per_vector", "Generation per vector", count as f64),
            ] {
                let definition = MetricDefinition::new(
                    format!("n{count}_{suffix}"),
                    format!("{label} ({count} vectors)"),
                    MetricUnit::Nanoseconds,
                    MetricDirection::LowerIsBetter,
                    MetricTolerance::default_timing(),
                    cmp.clone(),
                )?;
                let values: Vec<_> = samples
                    .samples
                    .iter()
                    .map(|value| value / divisor)
                    .collect();
                metrics.push(
                    MetricValue::from_samples(definition, &values)?
                        .with_sampling(samples.record.clone()),
                );
            }
        }

        if request.modes.contains(&MetricMode::Allocations)
            || request.modes.contains(&MetricMode::Memory)
        {
            // Keep the result alive through the snapshot; its destruction is
            // outside the measured interval.
            let (paths, snapshot) = measure_operation_snapshot(|| {
                black_box(generate_radial_vectors(black_box(&config)).unwrap())
            });
            assert_eq!(paths.len(), count);
            if request.modes.contains(&MetricMode::Allocations) {
                let counters = snapshot.counters;
                let bytes = counters
                    .allocated_bytes
                    .saturating_add(counters.reallocated_bytes);
                for (suffix, label, unit, value) in [
                    (
                        "allocation_calls",
                        "Allocation calls including reallocations",
                        MetricUnit::Count,
                        counters.allocation_count as f64,
                    ),
                    (
                        "reallocation_calls",
                        "Reallocation calls",
                        MetricUnit::Count,
                        counters.reallocation_count as f64,
                    ),
                    (
                        "deallocation_calls",
                        "Deallocation calls including reallocations",
                        MetricUnit::Count,
                        counters.deallocation_count as f64,
                    ),
                    (
                        "requested_bytes",
                        "Requested allocation bytes",
                        MetricUnit::Bytes,
                        bytes as f64,
                    ),
                    (
                        "calls_per_vector",
                        "Allocation calls per vector",
                        MetricUnit::Count,
                        counters.allocation_count as f64 / count as f64,
                    ),
                    (
                        "bytes_per_vector",
                        "Requested bytes per vector",
                        MetricUnit::Bytes,
                        bytes as f64 / count as f64,
                    ),
                ] {
                    let definition = MetricDefinition::new(
                        format!("n{count}_{suffix}"),
                        format!("{label} ({count} vectors)"),
                        unit,
                        MetricDirection::LowerIsBetter,
                        MetricTolerance::exact(),
                        comparison(
                            request,
                            count,
                            MetricMode::Allocations,
                            MetricAggregation::Single,
                        )
                        .deterministic(),
                    )?;
                    metrics.push(MetricValue::from_value(definition, value)?);
                }
            }
            if request.modes.contains(&MetricMode::Memory) {
                for (suffix, label, value) in [
                    (
                        "retained_bytes",
                        "Retained requested bytes",
                        snapshot.current_bytes as f64,
                    ),
                    (
                        "peak_bytes",
                        "Peak requested bytes",
                        snapshot.peak_bytes as f64,
                    ),
                ] {
                    let definition = MetricDefinition::new(
                        format!("n{count}_{suffix}"),
                        format!("{label} ({count} vectors)"),
                        MetricUnit::Bytes,
                        MetricDirection::LowerIsBetter,
                        MetricTolerance::exact(),
                        comparison(
                            request,
                            count,
                            MetricMode::Memory,
                            MetricAggregation::Single,
                        )
                        .deterministic(),
                    )?;
                    metrics.push(MetricValue::from_value(definition, value)?);
                }
            }
            drop(paths);
        }
    }
    Ok(metrics)
}

/**
 * Run the external benchmark entry point.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(RadialVectorsBenchmark);
    } else {
        println!("Run radial_vectors through boundless-benchmark.");
    }
}
