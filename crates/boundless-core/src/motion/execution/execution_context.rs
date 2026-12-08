use std::time::Duration;

use crate::{AxisSpace, MotionDiagnostics, Position, PrimitiveError};

/// Per-invocation view of committed coordinates and a controlled proposal channel.
///
/// Initialization, finalization and abort receive this context by shared reference.
///
/// ```compile_fail
/// use boundless_core::{ExecutionContext, Position};
///
/// /**
///  * Attempt to submit a proposal during a read-only lifecycle hook.
///  */
/// fn initialize(context: &ExecutionContext<'_>, target: Position) {
///     context.command_position(target).unwrap();
/// }
/// ```
pub struct ExecutionContext<'state> {
    commanded_position: &'state Position,
    execution_time: Duration,
    proposed_positions: Option<PositionProposal>,
    diagnostics: Option<MotionDiagnostics>,
    submission_error: Option<PrimitiveError>,
}

pub(super) enum PositionProposal {
    Single(Position),
    Chain(Vec<Position>),
}

impl PositionProposal {
    /**
     * Borrow the proposal as an ordered sequence without allocating for a single target.
     */
    pub(super) fn as_slice(&self) -> &[Position] {
        match self {
            Self::Single(position) => std::slice::from_ref(position),
            Self::Chain(positions) => positions,
        }
    }
}

impl<'state> ExecutionContext<'state> {
    /**
     * Open a proposal scope at the current commanded position and logical time.
     */
    pub(super) fn new(commanded_position: &'state Position, execution_time: Duration) -> Self {
        Self {
            commanded_position,
            execution_time,
            proposed_positions: None,
            diagnostics: None,
            submission_error: None,
        }
    }

    /**
     * Borrow the configured coordinate definitions.
     */
    pub fn axis_space(&self) -> &AxisSpace {
        self.commanded_position.axis_space()
    }

    /**
     * Borrow the commanded position as it was at the start of this invocation.
     */
    pub fn commanded_position(&self) -> &Position {
        self.commanded_position
    }

    /**
     * Return the logical time at the start of this invocation.
     */
    pub fn execution_time(&self) -> Duration {
        self.execution_time
    }

    /**
     * Propose a single target. The represented segment joins the committed position to it.
     */
    pub fn command_position(&mut self, position: Position) -> Result<(), PrimitiveError> {
        self.stage(PositionProposal::Single(position))
    }

    /**
     * Propose an ordered piecewise-linear chain. Omit the committed start and include the target
     * as the final position. Submit once per invocation and include all represented corners.
     * The executor validates the whole chain before committing its target.
     */
    pub fn command_positions(&mut self, positions: Vec<Position>) -> Result<(), PrimitiveError> {
        self.stage(PositionProposal::Chain(positions))
    }

    /**
     * Accept one structurally valid proposed position or chain for this invocation.
     */
    fn stage(&mut self, proposal: PositionProposal) -> Result<(), PrimitiveError> {
        let positions = proposal.as_slice();
        if self.proposed_positions.is_some() {
            return self.reject(
                "boundless.execution.multiple_proposals",
                "a primitive may submit one position proposal per invocation",
            );
        }
        if positions.is_empty() {
            return self.reject(
                "boundless.execution.empty_proposal",
                "a position proposal must include a target",
            );
        }
        if positions
            .iter()
            .any(|position| !self.axis_space().is_compatible(position.axis_space()))
        {
            return self.reject(
                "boundless.motion.incompatible_axis_space",
                "the proposal contains a position in an incompatible axis space",
            );
        }
        self.proposed_positions = Some(proposal);
        Ok(())
    }

    /**
     * Propose a position with optional diagnostics for the end of the invocation.
     */
    pub fn command_position_with_diagnostics(
        &mut self,
        position: Position,
        diagnostics: MotionDiagnostics,
    ) -> Result<(), PrimitiveError> {
        self.command_position(position)?;
        self.report_diagnostics(diagnostics)
    }

    /**
     * Report optional commanded velocity and normalized progress once per invocation.
     */
    pub fn report_diagnostics(
        &mut self,
        diagnostics: MotionDiagnostics,
    ) -> Result<(), PrimitiveError> {
        if self.diagnostics.is_some()
            || diagnostics
                .progress()
                .is_some_and(|progress| !(0.0..=1.0).contains(&progress))
            || diagnostics.commanded_velocity().is_some_and(|velocity| {
                velocity.axis_velocities().len() != self.axis_space().dimension()
            })
        {
            return self.reject(
                "boundless.execution.invalid_diagnostics",
                "duplicate diagnostics, invalid progress, or incompatible axis velocity count",
            );
        }
        self.diagnostics = Some(diagnostics);
        Ok(())
    }

    /**
     * Extract staged positions and diagnostics, rejecting ignored submission errors.
     */
    pub(super) fn into_proposal(
        self,
    ) -> Result<(Option<PositionProposal>, MotionDiagnostics), PrimitiveError> {
        if let Some(error) = self.submission_error {
            return Err(error);
        }
        Ok((
            self.proposed_positions,
            self.diagnostics.unwrap_or_default(),
        ))
    }

    /**
     * Retain a submission failure even if a primitive ignores the returned error.
     */
    fn reject(&mut self, code: &'static str, message: &'static str) -> Result<(), PrimitiveError> {
        let error = PrimitiveError::new(code, message).with_source("executor");
        self.submission_error.get_or_insert_with(|| error.clone());
        Err(error)
    }
}
