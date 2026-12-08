use std::time::Duration;

use boundless_core::{
    AxisSpace, CommandedVelocity, ExecutionContext, MotionDiagnostics, MotionExecutor,
    MotionPrimitive, Position, PrimitiveError, PrimitiveResult,
};

struct Submit {
    result: PrimitiveResult,
    positions: Vec<Position>,
    repeat_proposal: bool,
    diagnostics: Option<MotionDiagnostics>,
}

impl MotionPrimitive for Submit {
    /**
     * Describe the scripted proposal.
     */
    fn name(&self) -> &str {
        "submit"
    }

    /**
     * Stage the given chain and deliberately ignore its submission result.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        _budget: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        let start = context.commanded_position().clone();
        let _ = context.command_positions(self.positions.clone());
        assert_eq!(context.commanded_position(), &start);
        if self.repeat_proposal {
            let _ = context.command_position(start);
        }
        if let Some(diagnostics) = &self.diagnostics {
            let _ = context.report_diagnostics(diagnostics.clone());
        }
        Ok(self.result)
    }
}

/**
 * Create a single named axis and a finite position.
 */
fn position(axis: &str, value: f64) -> Position {
    AxisSpace::builder()
        .linear(axis)
        .build()
        .unwrap()
        .position([value])
        .unwrap()
}

/**
 * Reject overconsumption and partial positive time from a running primitive.
 */
#[test]
fn rejects_invalid_consumption_without_committing_the_target() {
    let budget = Duration::from_secs(2);
    for result in [
        PrimitiveResult::completed(Duration::from_secs(3)),
        PrimitiveResult::running(Duration::from_secs(1)),
        PrimitiveResult::running(Duration::ZERO),
    ] {
        let start = position("slide", 0.0);
        let mut executor = MotionExecutor::new(start.clone()).unwrap();
        executor
            .enqueue(Submit {
                result,
                positions: vec![position("slide", 3.0)],
                repeat_proposal: false,
                diagnostics: None,
            })
            .unwrap();
        executor.start().unwrap();
        let error = executor.tick(budget).unwrap_err();
        assert_eq!(
            error.fault().unwrap().code.as_str(),
            "boundless.execution.invalid_time_consumption"
        );
        assert_eq!(error.step().unwrap().remaining_time(), budget);
        assert_eq!(executor.snapshot().commanded_position(), &start);
    }
}

/**
 * Reject zero-time detours even when the chain ends at the starting position.
 */
#[test]
fn rejects_a_nonstationary_chain_without_time() {
    let start = position("slide", 0.0);
    let mut executor = MotionExecutor::new(start.clone()).unwrap();
    executor
        .enqueue(Submit {
            result: PrimitiveResult::completed(Duration::ZERO),
            positions: vec![position("slide", 3.0), start.clone()],
            repeat_proposal: false,
            diagnostics: None,
        })
        .unwrap();
    executor.start().unwrap();
    let error = executor.tick(Duration::ZERO).unwrap_err();
    assert_eq!(
        error.fault().unwrap().code.as_str(),
        "boundless.execution.zero_time_motion"
    );
    assert_eq!(executor.snapshot().commanded_position(), &start);
}

/**
 * Enforce structural invariants even if the submitting primitive ignores every error.
 */
#[test]
fn latches_invalid_position_submissions_and_diagnostics() {
    let start = position("slide", 0.0);
    let target = position("slide", 1.0);
    let budget = Duration::from_secs(1);
    let wrong_count = CommandedVelocity::new(vec![Some(0.0), None], None).unwrap();
    for (positions, repeat_proposal, diagnostics, code) in [
        (
            vec![target.clone()],
            true,
            None,
            "boundless.execution.multiple_proposals",
        ),
        (vec![], false, None, "boundless.execution.empty_proposal"),
        (
            vec![position("other", 2.0)],
            false,
            None,
            "boundless.motion.incompatible_axis_space",
        ),
        (
            vec![target.clone()],
            false,
            Some(MotionDiagnostics::new().with_progress(f64::NAN)),
            "boundless.execution.invalid_diagnostics",
        ),
        (
            vec![target.clone()],
            false,
            Some(MotionDiagnostics::new().with_commanded_velocity(wrong_count)),
            "boundless.execution.invalid_diagnostics",
        ),
    ] {
        let mut executor = MotionExecutor::new(start.clone()).unwrap();
        executor
            .enqueue(Submit {
                result: PrimitiveResult::running(budget),
                positions,
                repeat_proposal,
                diagnostics,
            })
            .unwrap();
        executor.start().unwrap();
        let error = executor.tick(budget).unwrap_err();
        assert_eq!(error.fault().unwrap().code.as_str(), code);
        assert_eq!(executor.snapshot().commanded_position(), &start);
        assert_eq!(executor.snapshot().execution_time(), Duration::ZERO);
    }
}

/**
 * Distinguish an explicit stationary diagnostic and zero progress from unavailable values.
 */
#[test]
fn exposes_optional_committed_diagnostics() {
    let start = position("slide", 0.0);
    let mut executor = MotionExecutor::new(start.clone()).unwrap();
    let budget = Duration::from_secs(1);
    let diagnostics = MotionDiagnostics::new()
        .with_commanded_velocity(CommandedVelocity::new(vec![Some(0.0)], None).unwrap())
        .with_progress(0.0);
    executor
        .enqueue(Submit {
            result: PrimitiveResult::running(budget),
            positions: vec![start],
            repeat_proposal: false,
            diagnostics: Some(diagnostics),
        })
        .unwrap();
    assert_eq!(executor.snapshot().primitive_progress(), None);
    executor.start().unwrap();
    let step = executor.tick(budget).unwrap();
    assert_eq!(step.snapshot().primitive_progress(), Some(0.0));
    let velocity = step.snapshot().commanded_velocity().unwrap();
    assert_eq!(velocity.axis_velocities(), &[Some(0.0)]);
    assert!(velocity.path_velocity().is_none());
}
