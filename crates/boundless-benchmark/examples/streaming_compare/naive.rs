//! Full sliding recomputation on the public batch planner, including every fit.

use std::collections::VecDeque;
use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::ForwardBackwardLookAhead;
use serde_json::{Value, json};

use super::fixture::Program;
use super::metrics::{Metrics, Phase};
use super::{Configuration, Result};

/**
 * Regenerate the entire known window after each micro-batch and retire a prefix at capacity.
 * Carry the selected physical exit speed to the next batch without exposing an open fragment
 * to the executor. Read cumulative profile times for the modeled trajectory.
 */
pub(super) fn run(configuration: &Configuration, metrics: &mut Metrics) -> Result<Value> {
    let (program, planner, mut window) = metrics.observe(Phase::Setup, || -> Result<_> {
        Ok((
            Program::new(configuration.case)?,
            MotionPlanner::new(),
            VecDeque::with_capacity(configuration.capacity),
        ))
    })?;
    let mut next = 0;
    let mut initial_speed = 0.0;
    let mut trajectory = Duration::ZERO;
    let mut prepared = 0;
    let mut junctions = 0;
    let mut updates = 0;
    let mut committed = 0;
    let mut peak_buffered = 0;
    let mut backpressure = 0;
    let mut first_available_after_blocks = None;
    while next < configuration.case.blocks {
        let count = configuration
            .microbatch
            .min(configuration.capacity - window.len())
            .min(configuration.case.blocks - next);
        assert!(count > 0);
        metrics.observe(Phase::Input, || -> Result<()> {
            for id in next..next + count {
                window.push_back(program.block(id)?);
            }
            Ok(())
        })?;
        next += count;
        let buffered = window.len();
        peak_buffered = peak_buffered.max(buffered);
        let fragment = metrics.observe(Phase::Plan, || {
            planner.plan_sequence_with_boundaries(
                window.make_contiguous(),
                &program.limits,
                configuration.case.law.implementation(),
                &ForwardBackwardLookAhead,
                MotionBoundary::velocity(initial_speed),
                MotionBoundary::velocity(0.0),
            )
        })?;
        if first_available_after_blocks.is_none() {
            metrics.first_executable();
            first_available_after_blocks = Some(next);
        }
        updates += 1;
        prepared += buffered;
        junctions += buffered - 1;
        let consume = if next == configuration.case.blocks {
            buffered
        } else if buffered == configuration.capacity {
            backpressure += 1;
            configuration.microbatch
        } else {
            0
        };
        if consume != 0 {
            let prefix_end = fragment.end_times()[consume - 1];
            initial_speed = fragment.boundary_velocities()[consume];
            trajectory += prefix_end;
            committed += consume;
            let sample = fragment.sample_at(prefix_end)?;
            assert!(
                sample
                    .position()
                    .as_slice()
                    .iter()
                    .enumerate()
                    .all(|(axis, value)| *value == program.coordinate(committed, axis))
            );
        }
        metrics.observe(Phase::Reclaim, || {
            drop(fragment);
            drop(window.drain(..consume));
        });
    }
    assert_eq!(committed, configuration.case.blocks);
    assert_eq!(initial_speed, 0.0);
    assert!(window.is_empty());
    metrics.observe(Phase::Teardown, || drop((window, planner, program)));
    Ok(json!({
        "trajectory_ns": trajectory.as_nanos(),
        "first_available_after_blocks": first_available_after_blocks,
        "max_buffered_blocks": peak_buffered, "full_window_drains": backpressure,
        "counts": {"prepared_segments": prepared, "junction_evaluations": junctions,
            "reachability_calls": prepared * 2, "propagation_visits": prepared * 2,
            "generated_profiles": prepared, "reused_profiles": 0, "certified_segments": 0,
            "conservative_commitments": committed, "publications": null,
            "planning_updates": updates },
    }))
}
