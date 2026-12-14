//! Measure the public batch planner and prepared execution before adding streaming.

mod clock;
mod fixture;
mod heap;
mod prepared;

use std::error::Error;
use std::hint::black_box;
use std::io::{self, Write};
use std::time::Instant;

use boundless_sdk::prelude::*;
use boundless_standard::ForwardBackwardLookAhead;
use serde_json::{Value, json};

use clock::thread_cpu_ns;
use fixture::{Case, Law, Program, Workload};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Timing,
    Allocations,
}

impl Mode {
    /**
     * Observe an operation in one mode, returning its result without destroying it.
     */
    fn measure<T>(self, operation: impl FnOnce() -> T) -> (T, Observation) {
        match self {
            Self::Timing => {
                let start = Instant::now();
                let result = black_box(operation());
                (
                    result,
                    Observation::Timing(start.elapsed().as_nanos() as u64),
                )
            }
            Self::Allocations => {
                let (result, counters) = heap::measure(|| black_box(operation()));
                (result, Observation::Allocations(counters))
            }
        }
    }
}

#[derive(Clone, Copy)]
enum Observation {
    Timing(u64),
    Allocations(heap::Heap),
}

impl Observation {
    /**
     * Report a single phase or heap measurement in the result stream.
     */
    fn report(self) -> Value {
        match self {
            Self::Timing(ns) => json!({"wall_ns": ns}),
            Self::Allocations(heap) => {
                json!({"heap": heap, "peak_above_return_bytes": heap.peak_above_return()})
            }
        }
    }
}

/**
 * Report raw samples with nearest-rank percentiles and minimum tail sample counts.
 */
fn latency(samples: &mut [u64]) -> Value {
    samples.sort_unstable();
    let percentile = |numerator: usize, minimum: usize| {
        (samples.len() >= minimum).then(|| samples[(samples.len() * numerator).div_ceil(100) - 1])
    };
    json!({
        "samples": samples.len(), "total_wall_ns": samples.iter().sum::<u64>(),
        "median_ns": percentile(50, 1), "p95_ns": percentile(95, 20),
        "p99_ns": percentile(99, 100), "max_observed_ns": samples.last(),
        "sorted_wall_ns": samples,
    })
}

/**
 * Emit and flush one complete result row so earlier cases survive later failures.
 */
fn emit(row: Value) -> Result<()> {
    let mut output = io::stdout().lock();
    serde_json::to_writer(&mut output, &row)?;
    output.write_all(b"\n")?;
    output.flush()?;
    Ok(())
}

/**
 * Verify plan shape, exact source geometry, and programmed stopping boundaries.
 */
fn verify(plan: &MotionPlan, blocks: &[MotionBlock]) {
    assert_eq!(plan.movements().len(), blocks.len());
    assert_eq!(plan.end_times().len(), blocks.len());
    assert_eq!(plan.boundary_velocities().len(), blocks.len() + 1);
    assert_eq!(plan.boundary_velocities()[0], 0.0);
    assert_eq!(plan.boundary_velocities()[blocks.len()], 0.0);
    for (index, (movement, block)) in plan.movements().iter().zip(blocks).enumerate() {
        assert_eq!(
            (movement.start(), movement.target()),
            block.geometry().endpoints()
        );
        assert_eq!(plan.source(index), Some(SegmentSource::Block(index)));
        assert!(!movement.duration().is_zero());
        if block.requires_stop() {
            assert_eq!(plan.boundary_velocities()[index + 1], 0.0);
        }
    }
}

/**
 * Measure the original batch API before measuring its executable plan separately.
 */
fn run(case: Case, mode: Mode, repetitions: usize, execute: bool) -> Result<()> {
    let program = Program::new(case)?;
    let planner = MotionPlanner::new();
    let (blocks, input) = mode.measure(|| {
        (0..case.blocks)
            .map(|id| program.block(id))
            .collect::<Result<Vec<_>>>()
    });
    let blocks = blocks?;
    let plan = || {
        planner.plan_sequence(
            black_box(&blocks),
            &program.limits,
            case.law.implementation(),
            &ForwardBackwardLookAhead,
        )
    };
    let (first_plan, first) = mode.measure(plan);
    let first_plan = first_plan?;
    verify(&first_plan, &blocks);
    let motion_ns = first_plan.duration().as_nanos();
    let first_movement_ns = first_plan.movements()[0].duration().as_nanos();
    let (plan_for_execution, measurement) = match mode {
        Mode::Timing => {
            drop(first_plan);
            drop(plan()?);
            drop(plan()?);
            let mut wall_samples = Vec::with_capacity(repetitions);
            let mut total_cpu = Some(0_u64);
            for _ in 0..repetitions {
                let cpu_start = thread_cpu_ns();
                let (measured_plan, Observation::Timing(wall_ns)) = mode.measure(plan) else {
                    unreachable!()
                };
                let cpu_end = thread_cpu_ns();
                total_cpu = total_cpu
                    .zip(cpu_start.zip(cpu_end))
                    .map(|(total, (start, end))| total + (end - start));
                let measured_plan = measured_plan?;
                assert_eq!(measured_plan.duration().as_nanos(), motion_ns);
                wall_samples.push(wall_ns);
            }
            let total_wall = wall_samples.iter().sum::<u64>();
            (
                execute.then(plan).transpose()?,
                json!({"latency": latency(&mut wall_samples), "warmup_plans": 2,
                "planning_thread_cpu_ns": total_cpu,
                "blocks_per_wall_second": (case.blocks * repetitions) as f64 * 1e9 / total_wall as f64}),
            )
        }
        Mode::Allocations => (Some(first_plan), first.report()),
    };
    emit(
        json!({"schema": 1, "case": case, "variant": "batch", "phase": "plan",
        "mode": if mode == Mode::Timing { "timing" } else { "allocations" },
        "first_plan": first.report(), "fixture_input": input.report(),
        "trajectory_ns": motion_ns, "first_movement_duration_ns": first_movement_ns,
        "prepared_segments": case.blocks, "interior_junctions": case.blocks - 1,
        "directional_reachability_calls": case.blocks * 2, "propagation_visits": case.blocks * 2,
        "generated_profiles": case.blocks, "reused_profiles": 0,
        "measurement": measurement}),
    )?;
    if execute && let Some(plan) = &plan_for_execution {
        prepared::run(case, mode, plan)?;
    }
    let ((), destructor) = mode.measure(|| drop(plan_for_execution));
    if let (Observation::Allocations(plan_heap), Observation::Allocations(drop_heap)) =
        (first, destructor)
    {
        let mut lifetime = plan_heap;
        lifetime.append(drop_heap);
        assert_eq!(
            lifetime.net(),
            0,
            "batch plan requested memory did not balance"
        );
    }
    Ok(())
}

/**
 * Resolve the default representative matrix or one explicit scale case.
 */
fn cases(arguments: &[String]) -> Result<(Vec<Case>, usize, bool)> {
    if arguments.is_empty() {
        let mut cases = Vec::new();
        for law in [Law::Trapezoidal, Law::SCurve] {
            for axes in [1, 3, 6, 12, 32, 64] {
                cases.push(Case {
                    blocks: 1_000,
                    axes,
                    law,
                    workload: Workload::Collinear,
                });
            }
            for workload in [
                Workload::Cam,
                Workload::Feeds,
                Workload::Stops,
                Workload::LongRange,
            ] {
                cases.push(Case {
                    blocks: 1_000,
                    axes: 3,
                    law,
                    workload,
                });
            }
        }
        return Ok((cases, 101, true));
    }
    let [blocks, axes, law, workload, repetitions, phase] = arguments else {
        return Err("expected blocks axes law workload repetitions batch|both".into());
    };
    let case = Case {
        blocks: blocks.parse()?,
        axes: axes.parse()?,
        law: match law.as_str() {
            "trapezoidal" => Law::Trapezoidal,
            "s_curve" => Law::SCurve,
            _ => return Err("unknown law".into()),
        },
        workload: match workload.as_str() {
            "collinear" => Workload::Collinear,
            "cam" => Workload::Cam,
            "feeds" => Workload::Feeds,
            "stops" => Workload::Stops,
            "long_range" => Workload::LongRange,
            _ => return Err("unknown workload".into()),
        },
    };
    let repetitions = repetitions.parse()?;
    if !(1..=1_000_000).contains(&case.blocks)
        || !(1..=64).contains(&case.axes)
        || !(1..=10_000).contains(&repetitions)
    {
        return Err("expected 1..=1000000 blocks, 1..=64 axes and 1..=10000 repetitions".into());
    }
    let execute = match phase.as_str() {
        "batch" => false,
        "both" => true,
        _ => return Err("unknown phase".into()),
    };
    Ok((vec![case], repetitions, execute))
}

/**
 * Run one measurement mode per process and print newline-delimited JSON.
 */
fn main() -> Result<()> {
    let mut arguments = std::env::args().skip(1);
    let mode = match arguments.next().as_deref() {
        Some("timing") => Mode::Timing,
        Some("allocations") => Mode::Allocations,
        _ => return Err("usage: streaming_baseline timing|allocations [blocks axes law workload repetitions batch|both]".into()),
    };
    let (cases, repetitions, execute) = cases(&arguments.collect::<Vec<_>>())?;
    for case in cases {
        run(case, mode, repetitions, execute)?;
    }
    Ok(())
}
