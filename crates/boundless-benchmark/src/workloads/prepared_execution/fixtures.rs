//! Connected movements, the position-limit validator and an external prepared primitive.

use std::time::Duration;

use boundless_sdk::{
    AxisLimit, AxisLimits, AxisSpace, CommandedVelocity, ExecutionContext, LinearPath,
    MotionDiagnostics, MotionExecutor, MotionPrimitive, Position, PrimitiveError, PrimitiveId,
    PrimitiveResult, TimedMovement,
};
use boundless_standard::{PositionLimitValidator, TimedMovementPrimitive};

use super::scenarios::{Case, Scenario};
use super::{Interface, affine_path, arc_path, common, error, s_curve_profile};
use crate::registry::BenchmarkError;

pub(super) struct Fixture {
    pub(super) executor: MotionExecutor<'static>,
    pub(super) ids: Vec<PrimitiveId>,
    pub(super) endpoints: Vec<Position>,
    pub(super) expected_position: Position,
    pub(super) expected_progress: Option<f64>,
    pub(super) expected_velocity: Option<CommandedVelocity>,
    pub(super) expected_elapsed: Option<Duration>,
}

/**
 * Construct one fresh executor, enqueue its complete input, and preactivate when required.
 */
pub(super) fn build(scenario: &Scenario) -> Result<Fixture, BenchmarkError> {
    let space = common::axis_space(scenario.axis_count, "linear")?;
    let movements = movements(scenario, &space)?;
    let first = &movements[0];
    let start = first.start().clone();
    let prelude = scenario.prelude();
    let (active, _) = scenario.queue();
    let (expected_position, expected_progress, expected_velocity, expected_elapsed) =
        if let Some(active) = active {
            let start_time: Duration = movements[..active]
                .iter()
                .map(TimedMovement::duration)
                .sum();
            let elapsed = prelude + scenario.consumed() - start_time;
            let (position, profile, velocity) = movements[active]
                .sample_at(elapsed)
                .map_err(error)?
                .into_parts();
            (
                position,
                Some(profile.progress()),
                if scenario.velocity { velocity } else { None },
                Some(elapsed),
            )
        } else {
            let position = if scenario.state() == boundless_sdk::ExecutionState::Faulted {
                first.sample_at(prelude).map_err(error)?.position().clone()
            } else {
                first.target().clone()
            };
            (position, None, None, None)
        };

    let mut builder = MotionExecutor::builder().initial_position(start);
    if matches!(scenario.case, Case::Validated | Case::ValidationFailure) {
        let mut limits = AxisLimits::builder(space.clone());
        for index in 0..space.dimension() {
            let upper = if index == 0 && scenario.case == Case::ValidationFailure {
                1.5
            } else {
                1000.0
            };
            limits = limits.axis(
                common::axis_name(index),
                AxisLimit::new(Some(-1000.0), Some(upper)).map_err(error)?,
            );
        }
        builder = builder.validator(PositionLimitValidator::new(limits.build().map_err(error)?));
    }
    let mut executor = builder.build().map_err(error)?;
    let endpoints = movements
        .iter()
        .map(|movement| movement.target().clone())
        .collect();
    let ids = match scenario.case {
        Case::Custom | Case::FaultReporting | Case::ProposalCapacity => {
            let measured = CustomSample::new(first, scenario.tick * 2)?;
            vec![
                executor
                    .enqueue(CustomPrimitive {
                        prelude: CustomSample::new(first, scenario.tick)?,
                        measured_diagnostics: measured.diagnostics,
                        measured_chain: [
                            first
                                .position_at(scenario.tick + scenario.tick / 2)
                                .map_err(error)?,
                            measured.waypoint,
                        ],
                        next: 0,
                        fault: scenario.case == Case::FaultReporting,
                    })
                    .map_err(error)?,
            ]
        }
        Case::GroupBoundary => {
            let mut queue = movements.into_iter().map(TimedMovementPrimitive::new);
            let mut ids = executor
                .enqueue_group(queue.by_ref().take(2))
                .map_err(error)?;
            ids.extend(executor.enqueue_group(queue).map_err(error)?);
            ids
        }
        _ => executor
            .enqueue_group(movements.into_iter().map(TimedMovementPrimitive::new))
            .map_err(error)?,
    };

    if scenario.interface == Interface::Prepared {
        executor.prepare(scenario.capacities()).map_err(error)?;
    }
    executor.start().map_err(error)?;
    if !prelude.is_zero() {
        let consumed = match scenario.interface {
            Interface::Owned => executor.tick(prelude).map_err(error)?.consumed_time(),
            Interface::Prepared => executor
                .tick_prepared(prelude)
                .map_err(error)?
                .consumed_time(),
        };
        if consumed != prelude {
            return Err(BenchmarkError::new(
                "preactivation failed to commit the setup interval",
            ));
        }
    }
    Ok(Fixture {
        executor,
        ids,
        endpoints,
        expected_position,
        expected_progress,
        expected_velocity,
        expected_elapsed,
    })
}

/**
 * Build a short connected queue or one long movement for the selected case.
 */
fn movements(scenario: &Scenario, space: &AxisSpace) -> Result<Vec<TimedMovement>, BenchmarkError> {
    let (short, _) = scenario.short_segment();
    let tick = scenario.tick;
    let linear =
        |index, duration| TimedMovement::new(affine_path(space, index)?, duration).map_err(error);
    match scenario.case {
        Case::PhaseBoundary => {
            let movement = TimedMovement::from_boxed_with_profile(
                Box::new(affine_path(space, 0)?),
                s_curve_profile()?,
            )
            .map_err(error)?;
            let before = movement
                .profile_sample_at(scenario.prelude())
                .map_err(error)?;
            let after = movement
                .profile_sample_at(scenario.prelude() + tick)
                .map_err(error)?;
            if !before.jerk().is_some_and(|jerk| jerk > 0.0) || after.jerk() != Some(0.0) {
                return Err(BenchmarkError::new(
                    "tick does not straddle the first S-curve phase boundary",
                ));
            }
            Ok(vec![movement])
        }
        Case::LineToArc | Case::ArcToLine => {
            let (start, arc, end) = arc_path(space)?;
            let (first, second) = if scenario.case == Case::LineToArc {
                let approach = LinearPath::new(start, arc.start().clone()).map_err(error)?;
                (
                    TimedMovement::new(approach, short),
                    TimedMovement::new(arc, tick * 2),
                )
            } else {
                let departure = LinearPath::new(arc.target().clone(), end).map_err(error)?;
                (
                    TimedMovement::new(arc, short),
                    TimedMovement::new(departure, tick * 2),
                )
            };
            Ok(vec![first.map_err(error)?, second.map_err(error)?])
        }
        Case::LinearBoundary => Ok(vec![linear(0, short)?, linear(1, tick * 2)?]),
        Case::GroupBoundary => Ok(vec![
            linear(0, short)?,
            linear(1, short)?,
            linear(2, tick * 2)?,
            linear(3, tick * 2)?,
        ]),
        Case::Completion => Ok(vec![linear(0, tick * 2)?, linear(1, tick * 2)?]),
        Case::Multiple | Case::EventCapacity | Case::RetirementCapacity | Case::TransitionLimit => {
            Ok(vec![
                linear(0, short)?,
                linear(1, short)?,
                linear(2, tick * 2)?,
            ])
        }
        Case::FinalCompletion | Case::Reclaim => Ok(vec![linear(0, short)?]),
        _ => Ok(vec![linear(0, tick * 4)?]),
    }
}

struct CustomSample {
    waypoint: Position,
    diagnostics: MotionDiagnostics,
}

impl CustomSample {
    /**
     * Prepare owned reference inputs once so callbacks can submit them by reference.
     */
    fn new(movement: &TimedMovement, elapsed: Duration) -> Result<Self, BenchmarkError> {
        let (waypoint, profile, velocity) =
            movement.sample_at(elapsed).map_err(error)?.into_parts();
        let mut diagnostics = MotionDiagnostics::new().with_progress(profile.progress());
        if let Some(velocity) = velocity {
            diagnostics = diagnostics.with_commanded_velocity(velocity);
        }
        Ok(Self {
            waypoint,
            diagnostics,
        })
    }
}

struct CustomPrimitive {
    prelude: CustomSample,
    measured_diagnostics: MotionDiagnostics,
    measured_chain: [Position; 2],
    next: usize,
    fault: bool,
}

impl MotionPrimitive for CustomPrimitive {
    /**
     * Return the name associated with activation and diagnostics.
     */
    fn name(&self) -> &str {
        "benchmark prepared extension"
    }

    /**
     * Declare support for preallocated proposals and diagnostic reporting.
     */
    fn supports_prepared(&self) -> bool {
        true
    }

    /**
     * Submit stable inputs by reference or deliberately construct a real application fault.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        if self.fault && self.next == 1 {
            return Err(PrimitiveError::new(
                "benchmark.prepared_primitive_fault",
                "deliberate application fault while reporting an active invocation",
            ));
        }
        match self.next {
            0 => {
                context.command_position_ref(&self.prelude.waypoint)?;
                context.report_diagnostics_ref(&self.prelude.diagnostics)?;
            }
            1 => {
                context.command_positions_ref(&self.measured_chain)?;
                context.report_diagnostics_ref(&self.measured_diagnostics)?;
            }
            _ => {
                return Err(PrimitiveError::new(
                    "benchmark.fixture_exhausted",
                    "custom sample input exhausted",
                ));
            }
        }
        self.next += 1;
        Ok(PrimitiveResult::running(available))
    }
}
