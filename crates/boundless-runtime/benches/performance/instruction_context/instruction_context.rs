//! Measure non-real-time dialect linking and VM dispatch through public APIs.

extern crate boundless_sdk;

use std::{error::Error, hint::black_box, sync::Arc, time::Duration};

use boundless_benchmark::external::{
    ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
    MEASUREMENT_METHODOLOGY_VERSION, run_main,
};
use boundless_benchmark::measurement::allocations::{CountingAllocator, sample_allocations};
use boundless_benchmark::measurement::{SamplingPlan, sample_adaptive_average_ns};
use boundless_benchmark::metric::{
    MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
    MetricTolerance, MetricUnit, MetricValue,
};
use boundless_runtime::{InstructionContext, Limits, Runtime, run};
use boundless_sdk::gcode::{
    Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, SchemaError,
};
use boundless_sdk::state::{Access, Component, StateDefinition};

const ID: &str = "boundless-runtime:instruction_context";
const FIRST: &str = "/bench/first";
const SECOND: &str = "/bench/second";
const LIMITS: Limits = Limits {
    velocity: 10.0,
    acceleration: 20.0,
    jerk: 100.0,
    cycle: Duration::from_millis(1),
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

#[derive(Clone, Copy)]
enum Action {
    Declare,
    Noop,
    Read,
    Update,
}

struct Handler {
    definition: InstructionDefinition,
    action: Action,
}

impl Handler {
    fn new(selector: &str, action: Action) -> Self {
        Self {
            definition: InstructionDefinition::builder(selector).build().unwrap(),
            action,
        }
    }
}

impl Instruction<InstructionContext> for Handler {
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    fn declare_states(&self, component: &mut Component) {
        match self.action {
            Action::Declare => {
                for path in [FIRST, SECOND] {
                    component.declare(
                        StateDefinition::new(path, 0_i32)
                            .shared()
                            .external_access(Access::ReadOnly),
                    );
                }
            }
            Action::Noop => {}
            Action::Read => component.require_read::<i32>(FIRST),
            Action::Update => {
                component.require_read_write::<i32>(FIRST);
                component.require_write::<i32>(SECOND);
            }
        }
    }

    fn execute(
        &self,
        _: &Arguments,
        context: &mut InstructionContext,
    ) -> Result<(), InstructionError> {
        match self.action {
            Action::Declare | Action::Noop => {}
            Action::Read => {
                black_box(context.read::<i32>(FIRST)?);
            }
            Action::Update => {
                let value = context.read::<i32>(FIRST)? + 1;
                context.write(FIRST, value)?;
                context.write(SECOND, value)?;
            }
        }
        Ok(())
    }
}

fn dialect() -> Result<Dialect<InstructionContext>, SchemaError> {
    Dialect::builder("benchmark")
        .instruction(Handler::new("M1", Action::Declare))
        .instruction(Handler::new("M2", Action::Noop))
        .instruction(Handler::new("M3", Action::Read))
        .instruction(Handler::new("M4", Action::Update))
        .build()
}

fn link() -> Result<Runtime, boundless_runtime::SetupError> {
    let mut builder = Runtime::builder(&["X".to_owned()], |_| dialect())?;
    builder.allow_read("M3", FIRST)?;
    builder.allow_read("M4", FIRST)?;
    builder.allow_write("M4", FIRST)?;
    builder.allow_write("M4", SECOND)?;
    builder.link()
}

struct Benchmark;

impl ExternalBenchmark for Benchmark {
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: ID.into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match measure(request, &identity) {
            Ok(metrics) => ExternalResult::passed(&identity, metrics).expect("valid metrics"),
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

fn measure(
    request: &ExternalRequest,
    identity: &ExternalBenchmarkIdentity,
) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    let count = match request.parameters.get("instructions") {
        None => 256,
        Some(value) => value
            .as_integer()
            .and_then(|n| usize::try_from(n).ok())
            .filter(|n| (1..=100_000).contains(n))
            .ok_or("instructions must be an integer in 1..=100000")?,
    };
    let runtime = link()?;
    let mut metrics = Vec::new();
    let mut record = |workload: &str,
                      operations: usize,
                      mut operation: &mut dyn FnMut()|
     -> Result<(), Box<dyn Error>> {
        let comparable = |mode, aggregation| {
            MetricComparability::new(
                ID,
                identity.benchmark_version,
                identity.implementation_version,
                MEASUREMENT_METHODOLOGY_VERSION,
                mode,
                aggregation,
            )
            .with_parameter("workload", workload)
            .with_parameter("operations", operations.to_string())
            .with_parameter("axes", "1")
            .with_parameter("warmup", plan.warmup_operations.to_string())
            .with_parameter("iterations", plan.iterations.to_string())
        };
        if request.modes.contains(&MetricMode::Latency) {
            let timing = sample_adaptive_average_ns(&plan, &mut operation)?;
            let comparison = comparable(MetricMode::Latency, MetricAggregation::Median)
                .with_parameter("min_samples", plan.min_samples.to_string())
                .with_parameter("max_samples", plan.max_samples.to_string())
                .with_parameter("budget_ns", plan.budget.as_nanos().to_string())
                .with_parameter(
                    "relative_sample_error_target",
                    plan.relative_sample_error.to_string(),
                );
            let definition = MetricDefinition::new(
                format!("{workload}_ns"),
                format!("{workload} time per operation"),
                MetricUnit::Nanoseconds,
                MetricDirection::LowerIsBetter,
                MetricTolerance::default_timing(),
                comparison,
            )?;
            let samples: Vec<_> = timing
                .samples
                .iter()
                .map(|n| n / operations as f64)
                .collect();
            metrics.push(
                MetricValue::from_samples(definition, &samples)?.with_sampling(timing.record),
            );
        }
        if request.modes.contains(&MetricMode::Allocations) {
            let allocation =
                sample_allocations(plan.warmup_operations, plan.iterations, &mut operation)?;
            for (suffix, unit, value) in [
                (
                    "calls",
                    MetricUnit::Count,
                    allocation.allocations_per_operation(plan.iterations),
                ),
                (
                    "bytes",
                    MetricUnit::Bytes,
                    allocation.bytes_per_operation(plan.iterations),
                ),
            ] {
                let definition = MetricDefinition::new(
                    format!("{workload}_{suffix}"),
                    format!("{workload} {suffix} per operation"),
                    unit,
                    MetricDirection::LowerIsBetter,
                    MetricTolerance::exact(),
                    comparable(MetricMode::Allocations, MetricAggregation::Single).deterministic(),
                )?;
                metrics.push(MetricValue::from_value(
                    definition,
                    value / operations as f64,
                )?);
            }
        }
        Ok(())
    };

    record("builder_link", 1, &mut || {
        black_box(link().expect("verified dialect"));
    })?;
    for (name, selector, expected) in [
        ("noop_dispatch", "M2", 0),
        ("typed_read", "M3", 0),
        ("atomic_update", "M4", count as i32),
    ] {
        let program = Arc::new(runtime.compile(&format!("{selector}\n").repeat(count))?);
        let mut execute = || {
            run(Arc::clone(&program), &[0.0], LIMITS, |_| {
                panic!("unexpected motion")
            })
            .expect("verified program");
        };
        execute();
        assert_eq!(
            runtime.external().read(FIRST)?.as_i64(),
            Some(i64::from(expected))
        );
        assert_eq!(
            runtime.external().read(SECOND)?.as_i64(),
            Some(i64::from(expected))
        );
        record(name, count, &mut execute)?;
    }
    Ok(metrics)
}

fn main() {
    run_main(Benchmark);
}
