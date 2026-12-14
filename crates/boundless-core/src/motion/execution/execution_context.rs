use std::time::Duration;

use boundless_math::Scalar;

use crate::{
    AxisSpace, CommandedVelocity, MotionDiagnostics, MotionError, Position, PrimitiveError,
    PrimitiveResult, TimedMovement,
};

use super::proposal_storage::ProposalStorage;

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
    diagnostics_submitted: bool,
    submission_error: Option<PrimitiveError>,
    storage: Option<&'state mut ProposalStorage>,
    prepared: bool,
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

    /**
     * Move the final target out of a validated owned proposal.
     */
    pub(super) fn into_target(self) -> Option<Position> {
        match self {
            Self::Single(position) => Some(position),
            Self::Chain(mut positions) => positions.pop(),
        }
    }
}

impl<'state> ExecutionContext<'state> {
    /**
     * Open a proposal scope at the current commanded position and logical time.
     */
    pub(super) fn new(commanded_position: &'state Position, execution_time: Duration) -> Self {
        Self::with_storage(commanded_position, execution_time, None)
    }

    /**
     * Open an invocation with optional prepared storage for proposals and diagnostics.
     */
    pub(super) fn with_storage(
        commanded_position: &'state Position,
        execution_time: Duration,
        storage: Option<&'state mut ProposalStorage>,
    ) -> Self {
        let prepared = storage.is_some();
        Self {
            commanded_position,
            execution_time,
            proposed_positions: None,
            diagnostics: None,
            diagnostics_submitted: false,
            submission_error: None,
            storage,
            prepared,
        }
    }

    /**
     * Expose execution mode to read-only lifecycle hooks without borrowing proposal storage.
     */
    pub(super) fn for_lifecycle(
        commanded_position: &'state Position,
        execution_time: Duration,
        prepared: bool,
    ) -> Self {
        let mut context = Self::new(commanded_position, execution_time);
        context.prepared = prepared;
        context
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
     * Report whether borrowed submissions use reusable prepared storage.
     */
    pub fn is_prepared(&self) -> bool {
        self.prepared
    }

    /**
     * Verify the axis definitions and exact endpoint required at activation.
     */
    pub fn check_movement_start(&self, movement: &TimedMovement) -> Result<(), PrimitiveError> {
        if !self.axis_space().is_compatible(movement.axis_space()) {
            return Err(self.movement_error(
                "boundless.motion.incompatible_axis_space",
                "the timed movement uses an incompatible axis space",
            ));
        }
        if self.commanded_position() != movement.start() {
            return Err(self.movement_error(
                "boundless.motion.discontinuous_path",
                "the timed movement start must match the current commanded position",
            ));
        }
        Ok(())
    }

    /**
     * Use the compact prepared error only when the callback is in a prepared invocation.
     */
    fn movement_error(&self, code: &'static str, message: &'static str) -> PrimitiveError {
        if self.is_prepared() {
            PrimitiveError::prepared(code, "primitive", message)
        } else {
            PrimitiveError::new(code, message).with_source("primitive")
        }
    }

    /**
     * Propose an owned target. Prepared callbacks can use command_position_ref to reuse storage.
     * The supplied target's backing storage is released by this call in prepared mode.
     */
    pub fn command_position(&mut self, position: Position) -> Result<(), PrimitiveError> {
        self.stage(PositionProposal::Single(position))
    }

    /**
     * Propose an ordered piecewise-linear chain. Omit the committed start and include the target
     * as the final position. Submit once per invocation and include all represented corners.
     * The executor validates the whole chain before committing its target.
     * Prepared callbacks can use command_positions_ref to reuse storage.
     * The supplied chain's backing storage is released by this call in prepared mode.
     */
    pub fn command_positions(&mut self, positions: Vec<Position>) -> Result<(), PrimitiveError> {
        self.stage(PositionProposal::Chain(positions))
    }

    /**
     * Submit a borrowed target, copying it into prepared storage when available.
     */
    pub fn command_position_ref(&mut self, position: &Position) -> Result<(), PrimitiveError> {
        self.stage_borrowed(std::slice::from_ref(position), || {
            PositionProposal::Single(position.clone())
        })
    }

    /**
     * Submit all waypoints in order, copying them into prepared storage when available.
     */
    pub fn command_positions_ref(&mut self, positions: &[Position]) -> Result<(), PrimitiveError> {
        self.stage_borrowed(positions, || PositionProposal::Chain(positions.to_vec()))
    }

    /**
     * Advance a timed movement by up to the supplied budget and submit its sample.
     * Initialize elapsed time to zero and keep it with the active movement.
     */
    #[inline]
    pub fn advance_movement(
        &mut self,
        movement: &TimedMovement,
        elapsed: &mut Duration,
        budget: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        let duration = movement.duration();
        let remaining = duration.checked_sub(*elapsed).ok_or_else(|| {
            self.latch(self.movement_error(
                "boundless.motion.interpolation_failed",
                "elapsed time exceeds the timed movement duration",
            ))
        })?;
        let consumed = budget.min(remaining);
        *elapsed += consumed;
        self.command_movement(movement, *elapsed)?;
        Ok(if *elapsed == duration {
            PrimitiveResult::completed(consumed)
        } else {
            PrimitiveResult::running(consumed)
        })
    }

    /**
     * Sample one timed movement and propose its position and available diagnostics.
     */
    pub fn command_movement(
        &mut self,
        movement: &TimedMovement,
        elapsed: Duration,
    ) -> Result<(), PrimitiveError> {
        if self.is_prepared() {
            self.check_proposal_count(1)?;
            self.check_axis_space(movement.axis_space())?;
            self.check_diagnostics(None, None)?;
            if let Some(storage) = &mut self.storage
                && let Err(error) = storage.stage_movement(movement, elapsed)
            {
                let (code, message) = match error {
                    MotionError::IncompatibleAxisSpace => (
                        "boundless.motion.incompatible_axis_space",
                        "the timed movement uses an incompatible axis space",
                    ),
                    MotionError::ElapsedOutOfRange { .. } => (
                        "boundless.motion.interpolation_failed",
                        "elapsed time exceeds the timed movement duration",
                    ),
                    MotionError::Profile(_) => (
                        "boundless.motion.interpolation_failed",
                        "the timed movement profile reported an invalid sample",
                    ),
                    MotionError::NonFiniteCoordinate { .. } => (
                        "boundless.motion.interpolation_failed",
                        "the timed movement produced a non-finite coordinate",
                    ),
                    MotionError::CommandedVelocity(_) => (
                        "boundless.motion.interpolation_failed",
                        "the timed movement produced invalid velocity diagnostics",
                    ),
                    _ => (
                        "boundless.motion.interpolation_failed",
                        "the timed movement could not be sampled",
                    ),
                };
                let failure = PrimitiveError::sampling_failure(
                    code,
                    message,
                    error,
                    &mut storage.sampling_cause,
                );
                return Err(self.latch(failure));
            }
            return Ok(());
        }

        let (position, sample, velocity) = movement
            .sample_at(elapsed)
            .map_err(|error| self.latch(error.into()))?
            .into_parts();
        let mut diagnostics = MotionDiagnostics::new().with_progress(sample.progress());
        if let Some(velocity) = velocity {
            diagnostics = diagnostics.with_commanded_velocity(velocity);
        }
        self.command_position_with_diagnostics(position, diagnostics)
    }

    /**
     * Stage one owned proposal, retaining the waypoint order.
     */
    fn stage(&mut self, proposal: PositionProposal) -> Result<(), PrimitiveError> {
        self.check_positions(proposal.as_slice())?;
        if let Some(storage) = &mut self.storage {
            storage.stage_positions(proposal.as_slice());
        } else {
            self.proposed_positions = Some(proposal);
        }
        Ok(())
    }

    /**
     * Stage a borrowed proposal without constructing owned waypoints in a prepared invocation.
     */
    fn stage_borrowed(
        &mut self,
        positions: &[Position],
        to_owned: impl FnOnce() -> PositionProposal,
    ) -> Result<(), PrimitiveError> {
        self.check_positions(positions)?;
        if let Some(storage) = &mut self.storage {
            storage.stage_positions(positions);
        } else {
            self.proposed_positions = Some(to_owned());
        }
        Ok(())
    }

    /**
     * Check the submission count and the ordered axis definitions of every waypoint.
     */
    fn check_positions(&mut self, positions: &[Position]) -> Result<(), PrimitiveError> {
        self.check_proposal_count(positions.len())?;
        for position in positions {
            self.check_axis_space(position.axis_space())?;
        }
        Ok(())
    }

    /**
     * Enforce one nonempty proposal and its prepared capacity before staging any work.
     */
    fn check_proposal_count(&mut self, count: usize) -> Result<(), PrimitiveError> {
        if self.proposed_positions.is_some()
            || self
                .storage
                .as_deref()
                .is_some_and(ProposalStorage::has_positions)
        {
            return self.reject(
                "boundless.execution.multiple_proposals",
                "a primitive may submit one position proposal per invocation",
            );
        }
        if count == 0 {
            return self.reject(
                "boundless.execution.empty_proposal",
                "a position proposal must include a target",
            );
        }
        if self
            .storage
            .as_deref()
            .is_some_and(|storage| count > storage.capacity())
        {
            return self.reject(
                "boundless.execution.proposal_capacity",
                "the proposal exceeds the prepared waypoint capacity",
            );
        }
        Ok(())
    }

    /**
     * Reject axis definitions incompatible with the executor's configured coordinates.
     */
    fn check_axis_space(&mut self, axis_space: &AxisSpace) -> Result<(), PrimitiveError> {
        if !self.axis_space().is_compatible(axis_space) {
            return self.reject(
                "boundless.motion.incompatible_axis_space",
                "the proposal contains a position in an incompatible axis space",
            );
        }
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
     * Prepared callbacks can use report_diagnostics_ref to retain the supplied report.
     */
    pub fn report_diagnostics(
        &mut self,
        diagnostics: MotionDiagnostics,
    ) -> Result<(), PrimitiveError> {
        let progress = diagnostics.progress();
        let velocity = diagnostics.commanded_velocity();
        self.check_diagnostics(progress, velocity)?;
        if let Some(storage) = &mut self.storage {
            storage.stage_diagnostics(progress, velocity);
        } else {
            self.diagnostics = Some(diagnostics);
        }
        Ok(())
    }

    /**
     * Submit borrowed diagnostics, copying available values into prepared storage.
     * A prepared callback must retain its custom path unit until the primitive retires.
     */
    pub fn report_diagnostics_ref(
        &mut self,
        diagnostics: &MotionDiagnostics,
    ) -> Result<(), PrimitiveError> {
        let progress = diagnostics.progress();
        let velocity = diagnostics.commanded_velocity();
        self.check_diagnostics(progress, velocity)?;
        if let Some(storage) = &mut self.storage {
            storage.stage_diagnostics(progress, velocity);
        } else {
            self.diagnostics = Some(diagnostics.clone());
        }
        Ok(())
    }

    /**
     * Report known zero axis velocity without proposing a position.
     */
    pub fn report_stationary(&mut self) -> Result<(), PrimitiveError> {
        self.check_diagnostics(None, None)?;
        if let Some(storage) = &mut self.storage {
            storage.stage_stationary();
        } else {
            self.diagnostics = Some(MotionDiagnostics::new().with_commanded_velocity(
                CommandedVelocity::stationary(self.axis_space().dimension()),
            ));
        }
        Ok(())
    }

    /**
     * Enforce one report with valid normalized progress and axis velocity count.
     */
    fn check_diagnostics(
        &mut self,
        progress: Option<Scalar>,
        velocity: Option<&CommandedVelocity>,
    ) -> Result<(), PrimitiveError> {
        if self.diagnostics_submitted
            || progress.is_some_and(|value| !(0.0..=1.0).contains(&value))
            || velocity
                .is_some_and(|value| value.axis_velocities().len() != self.axis_space().dimension())
        {
            return self.reject(
                "boundless.execution.invalid_diagnostics",
                "duplicate diagnostics, invalid progress, or incompatible axis velocity count",
            );
        }
        self.diagnostics_submitted = true;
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
        let error = if self.is_prepared() {
            PrimitiveError::prepared(code, "executor", message)
        } else {
            PrimitiveError::new(code, message).with_source("executor")
        };
        Err(self.latch(error))
    }

    /**
     * Preserve the first rejection for primitives that ignore submission errors.
     */
    fn latch(&mut self, error: PrimitiveError) -> PrimitiveError {
        self.submission_error.get_or_insert_with(|| error.clone());
        error
    }
}
