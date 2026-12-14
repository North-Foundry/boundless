//! Drive the production streaming planner and prepared executor on a bounded feed.

use std::hint::black_box;
use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{AdaptiveWindow, FixedWindow, ForwardBackwardLookAhead};
use serde_json::{Value, json};

use super::fixture::Program;
use super::metrics::{Metrics, Phase};
use super::{Configuration, Result, Variant};

const EXECUTION: ExecutionCapacities = ExecutionCapacities {
    events: 3,
    proposals: 1,
    retirements: 1,
    transitions: 1,
    velocity: true,
};

/**
 * Measure staging and transactional publication separately with immediate publication when ready.
 */
fn update(metrics: &mut Metrics, stream: &mut StreamingPlanner<'_>) -> Result<bool> {
    if metrics.observe(Phase::Plan, || stream.stage())? {
        metrics.observe(Phase::Publish, || stream.publish())?;
        metrics.first_executable();
        Ok(true)
    } else {
        Ok(false)
    }
}

/**
 * Read the prepared tick's borrowed observations without constructing snapshots.
 */
fn tick<'step>(
    stream: &'step mut StreamingPlanner<'_>,
    budget: Duration,
) -> std::result::Result<PreparedStep<'step>, PreparationError> {
    let step = stream.tick_prepared(black_box(budget))?;
    black_box(step.commanded_position().as_slice());
    black_box(step.commanded_velocity());
    black_box(step.events());
    Ok(step)
}

/**
 * Check checked-capacity progress and exact caller-supplied logical time.
 */
fn check(step: &PreparedStep<'_>, budget: Duration) -> Result<()> {
    if step.outcome() != PreparedOutcome::Complete
        || step.consumed_time() != budget
        || !step.remaining_time().is_zero()
        || step.fault().is_some()
    {
        return Err(format!(
            "prepared probe failed at {:?}: {:?}, {:?}",
            step.execution_time(),
            step.outcome(),
            step.fault()
        )
        .into());
    }
    Ok(())
}

/**
 * Execute one available movement with an activation, interior tick and exact completion.
 */
fn execute(
    metrics: &mut Metrics,
    stream: &mut StreamingPlanner<'_>,
    program: &Program,
    id: usize,
) -> Result<Duration> {
    let duration = stream
        .movement(0)
        .ok_or("capacity pressure without a published movement")?
        .duration();
    let primitive = stream
        .primitive_id(0)
        .ok_or("missing published primitive identifier")?;
    assert_eq!(stream.source_id(0), Some(id as u64));
    let activation = metrics.observe(Phase::TickActivation, || tick(stream, Duration::ZERO))?;
    check(&activation, Duration::ZERO)?;
    let start_time = activation.execution_time();
    assert_eq!(
        activation.events(),
        &[PreparedEvent::PrimitiveStarted {
            primitive_id: primitive,
            execution_time: start_time
        }]
    );

    let cycle = (duration / 8).min(Duration::from_millis(1));
    assert!(cycle >= Duration::from_nanos(2));
    let step = metrics.observe(Phase::TickSteady, || tick(stream, cycle))?;
    check(&step, cycle)?;
    assert_eq!(step.active_primitive(), Some(primitive));
    assert!(step.events().is_empty());
    assert!(step.commanded_velocity().is_some());

    // Fast-forward inside this movement in a checked heap-free call. Only the
    // final cycle-sized tick contributes to boundary latency.
    let skip = duration - 2 * cycle;
    let step = metrics.observe(Phase::TickAdvance, || tick(stream, skip))?;
    check(&step, skip)?;
    assert!(step.events().is_empty());
    let step = metrics.observe(Phase::TickBoundary, || tick(stream, cycle))?;
    check(&step, cycle)?;
    assert_eq!(step.execution_time(), start_time + duration);
    assert_eq!(
        step.events().first(),
        Some(&PreparedEvent::PrimitiveCompleted {
            primitive_id: primitive,
            execution_time: start_time + duration
        })
    );
    assert!(
        step.completion_position(0)
            .ok_or("missing completion position")?
            .as_slice()
            .iter()
            .enumerate()
            .all(|(axis, value)| *value == program.coordinate(id + 1, axis))
    );
    assert_eq!(metrics.observe(Phase::Reclaim, || stream.reclaim()), 1);
    Ok(duration)
}

/**
 * Ingest deterministic micro-batches and drain on resource pressure or explicit end-of-input.
 */
pub(super) fn run(configuration: &Configuration, metrics: &mut Metrics) -> Result<Value> {
    let (program, planner) = metrics.observe(Phase::Setup, || -> Result<_> {
        Ok((Program::new(configuration.case)?, MotionPlanner::new()))
    })?;
    let fixed = FixedWindow { blocks: 1 };
    let adaptive = AdaptiveWindow {
        target_horizon: configuration.target,
        commit_horizon: configuration.commit,
    };
    let policy: &dyn StreamingPolicy = if configuration.variant == Variant::Adaptive {
        &adaptive
    } else {
        &fixed
    };
    let mut stream = metrics.observe(Phase::Setup, || -> Result<_> {
        let initial_point = program.block(0)?.geometry().endpoints().0.clone();
        Ok(StreamingPlanner::new(
            MotionExecutor::new(initial_point)?,
            &planner,
            &program.limits,
            configuration.case.law.implementation(),
            &ForwardBackwardLookAhead,
            policy,
            StreamingConfig {
                capacity: configuration.capacity,
                execution: EXECUTION,
                certification: matches!(
                    configuration.variant,
                    Variant::Certified | Variant::Adaptive
                ),
            },
        )?)
    })?;
    let mut next = 0;
    let mut done = 0;
    let mut peak_buffered = 0;
    let mut backpressure = 0;
    let mut updates = 0;
    let mut first_available_after_blocks = None;
    let mut trajectory = Duration::ZERO;
    while next < configuration.case.blocks {
        let count = configuration
            .microbatch
            .min(stream.remaining_capacity())
            .min(configuration.case.blocks - next);
        assert!(count > 0);
        // Preallocate only this fixed-size micro-batch. Move the entire batch to
        // push in one timed phase so CPU accounting does not add clocks per block.
        let blocks = metrics.observe(Phase::Input, || {
            (next..next + count)
                .map(|id| program.block(id))
                .collect::<Result<Vec<_>>>()
        })?;
        metrics.observe(Phase::PrepareBlock, || -> Result<()> {
            for (id, block) in (next..next + count).zip(blocks) {
                assert_eq!(stream.push(block)?, id as u64);
            }
            Ok(())
        })?;
        next += count;
        peak_buffered = peak_buffered.max(stream.len());
        let final_input = next == configuration.case.blocks;
        if final_input {
            metrics.observe(Phase::Input, || stream.finish())?;
        }
        if update(metrics, &mut stream)? && first_available_after_blocks.is_none() {
            first_available_after_blocks = Some(next);
        }
        updates += 1;
        if final_input || stream.remaining_capacity() == 0 {
            let drain = if final_input {
                stream.len()
            } else {
                backpressure += 1;
                configuration.microbatch.min(stream.published())
            };
            if drain == 0 {
                return Err("capacity pressure without a published movement".into());
            }
            for _ in 0..drain {
                trajectory += execute(metrics, &mut stream, &program, done)?;
                done += 1;
            }
        }
    }
    assert!(stream.is_complete());
    assert_eq!(done, configuration.case.blocks);
    let stats = stream.stats();
    assert_eq!(stats.prepared_segments, configuration.case.blocks as u64);
    metrics.observe(Phase::Teardown, || drop(stream));
    metrics.observe(Phase::Teardown, || drop((program, planner)));
    Ok(json!({
        "trajectory_ns": trajectory.as_nanos(),
        "first_available_after_blocks": first_available_after_blocks,
        "max_buffered_blocks": peak_buffered, "full_window_drains": backpressure,
        "counts": {"prepared_segments": stats.prepared_segments, "junction_evaluations": stats.junction_evaluations,
            "reachability_calls": stats.reachability_calls, "propagation_visits": stats.propagation_visits,
            "generated_profiles": stats.generated_profiles, "reused_profiles": stats.reused_profiles,
            "certified_segments": stats.certified_segments, "conservative_commitments": stats.conservative_commitments,
            "publications": stats.publications, "planning_updates": updates},
    }))
}
