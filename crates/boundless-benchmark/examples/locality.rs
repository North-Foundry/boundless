//! Compare axis scaling and executor working sets with the production tick APIs.
//!
//! Run `cargo run --release -p boundless-benchmark --example locality -- /private/tmp/locality-before.csv`.
//! Fixture construction and activation are outside every measurement. The CSV
//! separates per-call latency, batched throughput, and heap-counter passes.

use std::{
    env,
    fs::File,
    hint::black_box,
    io::{BufWriter, Write},
    time::Duration,
};

use boundless_benchmark::{
    measurement::{allocations, latency, throughput},
    registry::{BenchmarkError, PreparedWorkload},
    statistics,
};
use boundless_sdk::prelude::*;
use boundless_standard::{PositionLimitValidator, TimedMovementPrimitive};

const AXIS_COUNTS: &[usize] = &[1, 2, 3, 4, 6, 8, 12, 16, 24, 32, 64];
const FIXTURE_COUNTS: &[usize] = &[1, 4, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096];
const REPETITIONS: usize = 7;
const OPERATIONS: u64 = 4096;
const BATCH_SIZE: u64 = 256;
const TICK: Duration = Duration::from_millis(1);
const MOVEMENT_DURATION: Duration = Duration::from_secs(86_400);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Interface {
    Owned,
    Prepared,
}

#[derive(Clone, Copy)]
struct Variant {
    interface: Interface,
    validated: bool,
    velocity: bool,
}

impl Variant {
    /**
     * Return a stable variant name for machine-readable output.
     */
    fn name(self) -> &'static str {
        match (self.interface, self.validated, self.velocity) {
            (Interface::Owned, false, _) => "owned_unvalidated",
            (Interface::Owned, true, _) => "owned_validated",
            (Interface::Prepared, false, true) => "prepared_unvalidated_velocity",
            (Interface::Prepared, false, false) => "prepared_unvalidated_no_velocity",
            (Interface::Prepared, true, true) => "prepared_validated_velocity",
            (Interface::Prepared, true, false) => "prepared_validated_no_velocity",
        }
    }
}

struct ExecutorFixture {
    executor: MotionExecutor<'static>,
}

struct TickWorkload {
    fixtures: Vec<ExecutorFixture>,
    order: Vec<usize>,
    ticks_per_fixture: Vec<u64>,
    next: usize,
    variant: Variant,
}

impl TickWorkload {
    /**
     * Prepare and preactivate every executor before measurement begins.
     */
    fn new(axis_count: usize, fixture_count: usize, variant: Variant) -> Self {
        let mut axis_builder = AxisSpace::builder();
        let mut axis_names = Vec::with_capacity(axis_count);
        for index in 0..axis_count {
            let name = axis_name(index);
            axis_names.push(name.clone());
            axis_builder = axis_builder.linear(name);
        }
        let axes = axis_builder.build().expect("axis space construction");
        let start = axes
            .position(vec![0.0; axis_count])
            .expect("start position");
        let target = axes
            .position((0..axis_count).map(|i| (i + 1) as f64).collect::<Vec<_>>())
            .expect("target position");

        let mut fixtures = Vec::with_capacity(fixture_count);
        for _ in 0..fixture_count {
            let mut builder = MotionExecutor::builder().initial_position(start.clone());
            if variant.validated {
                let mut limits = AxisLimits::builder(axes.clone());
                for name in &axis_names {
                    limits = limits.axis(
                        name.clone(),
                        AxisLimit::new(Some(-1000.0), Some(1000.0)).expect("valid position bounds"),
                    );
                }
                builder = builder.validator(PositionLimitValidator::new(
                    limits.build().expect("axis limit construction"),
                ));
            }
            let mut executor = builder.build().expect("executor construction");
            let path = LinearPath::new(start.clone(), target.clone()).expect("linear path");
            let movement = TimedMovement::new(path, MOVEMENT_DURATION).expect("timed movement");
            executor
                .enqueue(TimedMovementPrimitive::new(movement))
                .expect("enqueue movement");
            if variant.interface == Interface::Prepared {
                executor
                    .prepare(ExecutionCapacities {
                        events: 3,
                        proposals: 1,
                        retirements: 1,
                        transitions: 1,
                        velocity: variant.velocity,
                    })
                    .expect("prepare executor");
            }
            executor.start().expect("start executor");
            fixtures.push(ExecutorFixture { executor });
        }

        let mut workload = Self {
            fixtures,
            order: (0..fixture_count).collect(),
            ticks_per_fixture: vec![1; fixture_count],
            next: 0,
            variant,
        };
        // Consume an activation tick for every resident executor before timing.
        for fixture in &mut workload.fixtures {
            Self::tick_for(variant, fixture);
        }
        workload
    }

    /**
     * Apply one public executor tick and drop its observation before returning.
     */
    fn tick_for(variant: Variant, fixture: &mut ExecutorFixture) {
        match variant.interface {
            Interface::Owned => {
                let step = fixture.executor.tick(TICK).expect("owned tick");
                assert_eq!(step.consumed_time(), TICK);
                assert_eq!(step.snapshot().state(), ExecutionState::Running);
                let position = step.snapshot().commanded_position().as_slice();
                let velocity = step.snapshot().commanded_velocity();
                assert!(velocity.is_some());
                black_box((position, velocity.map(CommandedVelocity::axis_velocities)));
            }
            Interface::Prepared => {
                let step = fixture.executor.tick_prepared(TICK).expect("prepared tick");
                assert_eq!(step.consumed_time(), TICK);
                assert_eq!(step.state(), ExecutionState::Running);
                let position = step.commanded_position().as_slice();
                let velocity = step.commanded_velocity();
                assert_eq!(velocity.is_some(), variant.velocity);
                black_box((position, velocity.map(CommandedVelocity::axis_velocities)));
            }
        }
    }

    /**
     * Select sequential or fixed-seed shuffled access to the resident fixtures.
     */
    fn set_access_order(&mut self, shuffled: bool) {
        self.order = (0..self.fixtures.len()).collect();
        if shuffled {
            let mut state = 0x9e37_79b9_7f4a_7c15u64;
            for index in (1..self.order.len()).rev() {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                self.order.swap(index, state as usize % (index + 1));
            }
        }
        self.next = 0;
    }
}

impl PreparedWorkload for TickWorkload {
    /**
     * Advance the next selected executor by one simulated millisecond.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let index = self.order[self.next % self.order.len()];
        self.next += 1;
        let fixture = &mut self.fixtures[index];
        match self.variant.interface {
            Interface::Owned => {
                let step = fixture
                    .executor
                    .tick(TICK)
                    .map_err(|error| BenchmarkError::new(error.to_string()))?;
                if step.consumed_time() != TICK
                    || step.snapshot().state() != ExecutionState::Running
                {
                    return Err(BenchmarkError::new(
                        "owned tick did not commit one running millisecond",
                    ));
                }
                let position = step.snapshot().commanded_position().as_slice();
                let velocity = step.snapshot().commanded_velocity();
                if velocity.is_none() {
                    return Err(BenchmarkError::new("owned tick omitted commanded velocity"));
                }
                black_box((position, velocity.map(CommandedVelocity::axis_velocities)));
            }
            Interface::Prepared => {
                let step = fixture
                    .executor
                    .tick_prepared(TICK)
                    .map_err(|error| BenchmarkError::new(error.to_string()))?;
                if step.consumed_time() != TICK || step.state() != ExecutionState::Running {
                    return Err(BenchmarkError::new(
                        "prepared tick did not commit one running millisecond",
                    ));
                }
                let position = step.commanded_position().as_slice();
                let velocity = step.commanded_velocity();
                if velocity.is_some() != self.variant.velocity {
                    return Err(BenchmarkError::new(
                        "prepared velocity observation did not match configuration",
                    ));
                }
                black_box((position, velocity.map(CommandedVelocity::axis_velocities)));
            }
        }
        self.ticks_per_fixture[index] += 1;
        Ok(())
    }

    /**
     * Confirm every fixture remains active after the measured prefix.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self
            .fixtures
            .iter()
            .zip(&self.ticks_per_fixture)
            .all(|(fixture, ticks)| {
                fixture.executor.state() == ExecutionState::Running
                    && fixture.executor.snapshot().execution_time()
                        == TICK
                            .checked_mul(u32::try_from(*ticks).expect("bounded tick count"))
                            .expect("bounded logical time")
            })
        {
            Ok(())
        } else {
            Err(BenchmarkError::new("fixture left the running state"))
        }
    }
}

/**
 * Build a stable distinct name for each configured axis.
 */
fn axis_name(index: usize) -> String {
    const PREFIXES: [&str; 6] = ["X", "Y", "Z", "A", "B", "C"];
    PREFIXES
        .get(index)
        .map_or_else(|| format!("U{}", index + 1), |name| (*name).to_owned())
}

/**
 * Measure one variant for one repetition and emit latency, throughput and heap rows.
 */
fn measure_variant(
    output: &mut impl Write,
    axes: usize,
    fixture_count: usize,
    variant: Variant,
    shuffled: bool,
    pair_order: &'static str,
) {
    let access = if shuffled { "shuffled" } else { "sequential" };
    let mut workload = TickWorkload::new(axes, fixture_count, variant);
    workload.set_access_order(shuffled);

    let mut latency_samples = Vec::with_capacity(OPERATIONS as usize * REPETITIONS);
    let mut throughput_samples = Vec::with_capacity(REPETITIONS);
    for _ in 0..REPETITIONS {
        latency_samples.extend(
            latency::measure_latency(&mut workload, OPERATIONS).expect("latency measurement"),
        );
        throughput_samples.push(
            throughput::measure_throughput(&mut workload, OPERATIONS, BATCH_SIZE)
                .expect("throughput measurement"),
        );
    }
    workload.verify().expect("workload verification");
    let latency = statistics::summarize(&latency_samples).expect("latency statistics");
    let mut throughput_rates: Vec<_> = throughput_samples
        .iter()
        .map(|sample| sample.operations_per_second())
        .collect();
    throughput_rates.sort_by(f64::total_cmp);
    let throughput_median = throughput_rates[throughput_rates.len() / 2];

    writeln!(
        output,
        "latency,{axes},{fixture_count},{},{access},{pair_order},{},{},{},{},{},{},{},{},,,,,,,,",
        variant.name(),
        latency.sample_count,
        latency.min_ns,
        latency.median_ns,
        latency.p95_ns.map_or(String::new(), |v| v.to_string()),
        latency.p99_ns.map_or(String::new(), |v| v.to_string()),
        latency.p999_ns.map_or(String::new(), |v| v.to_string()),
        latency.max_observed_ns,
        latency.mean_ns,
    )
    .expect("write latency row");
    writeln!(
        output,
        "throughput,{axes},{fixture_count},{},{access},{pair_order},{},,,,,,,,,{throughput_median},",
        variant.name(),
        OPERATIONS * REPETITIONS as u64,
    )
    .expect("write throughput row");

    let mut totals = allocations::AllocationCounters::default();
    for _ in 0..REPETITIONS {
        for _ in 0..OPERATIONS {
            let (result, counters) = allocations::measure_operation(|| workload.operation());
            result.expect("allocation measured operation");
            totals.allocation_count += counters.allocation_count;
            totals.zero_initialized_count += counters.zero_initialized_count;
            totals.reallocation_count += counters.reallocation_count;
            totals.deallocation_count += counters.deallocation_count;
            totals.allocated_bytes += counters.allocated_bytes;
            totals.reallocated_bytes += counters.reallocated_bytes;
            totals.deallocated_bytes += counters.deallocated_bytes;
        }
    }
    workload.verify().expect("allocation workload verification");
    writeln!(
        output,
        "allocations,{axes},{fixture_count},{},{access},{pair_order},{},,,,,,,,,{},{},{},{},{},{},{}",
        variant.name(),
        OPERATIONS * REPETITIONS as u64,
        totals.allocation_count,
        totals.zero_initialized_count,
        totals.reallocation_count,
        totals.deallocation_count,
        totals.allocated_bytes,
        totals.reallocated_bytes,
        totals.deallocated_bytes,
    )
    .expect("write allocation row");
}

/**
 * Run paired variants in alternating order to reduce drift between interfaces.
 */
fn run_pair(
    output: &mut impl Write,
    axes: usize,
    count: usize,
    left: Variant,
    right: Variant,
    shuffled: bool,
) {
    // Alternate owned/prepared order at the level of complete, independently prepared runs.
    let pair_order = if (axes + count).is_multiple_of(2) {
        "left_first"
    } else {
        "right_first"
    };
    if pair_order == "left_first" {
        measure_variant(output, axes, count, left, shuffled, pair_order);
        measure_variant(output, axes, count, right, shuffled, pair_order);
    } else {
        measure_variant(output, axes, count, right, shuffled, pair_order);
        measure_variant(output, axes, count, left, shuffled, pair_order);
    }
}

/**
 * Write all axis and working-set cases to the requested machine-readable CSV.
 */
fn main() {
    let output_path = env::args()
        .nth(1)
        .unwrap_or_else(|| "/private/tmp/locality-before.csv".to_owned());
    let file = File::create(output_path).expect("create output CSV");
    let mut output = BufWriter::new(file);
    writeln!(output, "metric,axis_count,fixture_count,variant,access_pattern,pair_order,sample_count,min_ns,median_ns,p95_ns,p99_ns,p999_ns,max_ns,mean_ns,throughput_ops_per_second,allocations_total,zeroed_allocations_total,reallocations_total,deallocations_total,allocated_bytes_total,reallocated_bytes_total,deallocated_bytes_total")
        .expect("write CSV header");

    let plain_owned = Variant {
        interface: Interface::Owned,
        validated: false,
        velocity: false,
    };
    let plain_prepared = Variant {
        interface: Interface::Prepared,
        validated: false,
        velocity: true,
    };
    let validated_owned = Variant {
        interface: Interface::Owned,
        validated: true,
        velocity: false,
    };
    let validated_prepared = Variant {
        interface: Interface::Prepared,
        validated: true,
        velocity: true,
    };
    let no_velocity = Variant {
        interface: Interface::Prepared,
        validated: false,
        velocity: false,
    };
    let validated_no_velocity = Variant {
        interface: Interface::Prepared,
        validated: true,
        velocity: false,
    };

    // Six required one-executor axis variants, including both velocity settings.
    for &axes in AXIS_COUNTS {
        run_pair(&mut output, axes, 1, plain_owned, plain_prepared, false);
        run_pair(
            &mut output,
            axes,
            1,
            validated_owned,
            validated_prepared,
            false,
        );
        measure_variant(&mut output, axes, 1, no_velocity, false, "standalone");
        measure_variant(
            &mut output,
            axes,
            1,
            validated_no_velocity,
            false,
            "standalone",
        );
    }

    // Four interface/validation variants for each specified resident pool size.
    for &count in FIXTURE_COUNTS {
        for shuffled in [false, true] {
            run_pair(
                &mut output,
                12,
                count,
                plain_owned,
                plain_prepared,
                shuffled,
            );
            run_pair(
                &mut output,
                12,
                count,
                validated_owned,
                validated_prepared,
                shuffled,
            );
        }
    }
    output.flush().expect("flush CSV");
}
