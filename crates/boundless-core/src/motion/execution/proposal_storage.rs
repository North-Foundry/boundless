use std::{sync::Arc, time::Duration};

use boundless_math::Scalar;

use crate::{CommandedVelocity, MotionError, MovementBuffer, Position, TimedMovement};

use super::{MotionDiagnostics, prepared::PreparationError};

#[derive(Default)]
enum StagedPositions {
    #[default]
    None,
    Chain(usize),
    Movement,
}

/// Reusable inputs and diagnostics for one prepared primitive invocation.
pub(super) struct ProposalStorage {
    waypoints: Vec<Position>,
    positions: StagedPositions,
    movement: MovementBuffer,
    pub(super) sampling_cause: Arc<MotionError>,
    stationary: Option<CommandedVelocity>,
    staged_diagnostics: MotionDiagnostics,
    active_diagnostics: Option<MotionDiagnostics>,
    previous_diagnostics: Option<MotionDiagnostics>,
}

impl ProposalStorage {
    /**
     * Allocate waypoint and diagnostic backing storage for the executor's axis space.
     */
    pub(super) fn new(
        initial: &Position,
        capacity: usize,
        velocity: bool,
    ) -> Result<Self, PreparationError> {
        let dimension = initial.axis_space().dimension();
        let mut waypoints = Vec::new();
        waypoints
            .try_reserve_exact(capacity)
            .map_err(|_| PreparationError::Capacity)?;
        waypoints.resize_with(capacity, || initial.clone());
        Ok(Self {
            waypoints,
            positions: StagedPositions::None,
            movement: MovementBuffer::new(initial.axis_space())
                .map_err(|_| PreparationError::Capacity)?,
            sampling_cause: Arc::new(MotionError::ZeroDuration),
            stationary: velocity.then(|| CommandedVelocity::stationary(dimension)),
            staged_diagnostics: MotionDiagnostics::reusable(dimension),
            active_diagnostics: Some(MotionDiagnostics::reusable(dimension)),
            previous_diagnostics: None,
        })
    }

    /**
     * Reset which values were submitted without dropping their storage.
     */
    pub(super) fn begin(&mut self) {
        self.positions = StagedPositions::None;
        self.staged_diagnostics.write_prepared(None, None);
    }

    /**
     * Return the maximum admissible number of waypoints.
     */
    pub(super) fn capacity(&self) -> usize {
        self.waypoints.len()
    }

    /**
     * Report whether one position proposal has already been staged.
     */
    pub(super) fn has_positions(&self) -> bool {
        !matches!(self.positions, StagedPositions::None)
    }

    /**
     * Copy a structurally validated chain into the prepared waypoint slots.
     */
    pub(super) fn stage_positions(&mut self, source: &[Position]) {
        for (destination, position) in self.waypoints.iter_mut().zip(source) {
            destination.copy_coordinates_from(position);
        }
        self.positions = StagedPositions::Chain(source.len());
    }

    /**
     * Sample one movement and stage the resulting position and diagnostics together.
     */
    pub(super) fn stage_movement(
        &mut self,
        movement: &TimedMovement,
        elapsed: Duration,
    ) -> Result<(), MotionError> {
        let profile =
            movement.sample_into(elapsed, &mut self.movement, self.stationary.is_some())?;
        self.positions = StagedPositions::Movement;
        self.staged_diagnostics
            .write_prepared(Some(profile.progress()), self.movement.commanded_velocity());
        Ok(())
    }

    /**
     * Borrow the full sequence used by validation, including a movement's single target.
     */
    pub(super) fn positions(&self) -> &[Position] {
        match self.positions {
            StagedPositions::None => &[],
            StagedPositions::Chain(count) => &self.waypoints[..count],
            StagedPositions::Movement => std::slice::from_ref(self.movement.position()),
        }
    }

    /**
     * Stage diagnostics, respecting the configured velocity observation setting.
     */
    pub(super) fn stage_diagnostics(
        &mut self,
        progress: Option<Scalar>,
        velocity: Option<&CommandedVelocity>,
    ) {
        let velocity = velocity.filter(|_| self.stationary.is_some());
        self.staged_diagnostics.write_prepared(progress, velocity);
    }

    /**
     * Stage the precomputed zero velocities for stationary motion.
     */
    pub(super) fn stage_stationary(&mut self) {
        self.staged_diagnostics
            .write_prepared(None, self.stationary.as_ref());
    }

    /**
     * Replace an active report's backing storage during preparation, preserving observations.
     */
    pub(super) fn prepare_active_diagnostics(&mut self, diagnostics: &mut MotionDiagnostics) {
        if let Some(mut reusable) = self.active_diagnostics.take() {
            let velocity = diagnostics
                .commanded_velocity()
                .filter(|_| self.stationary.is_some());
            reusable.write_prepared(diagnostics.progress(), velocity);
            // A legacy callback may have supplied the only reference to its path unit.
            self.previous_diagnostics = Some(std::mem::replace(diagnostics, reusable));
        }
    }

    /**
     * Publish staged diagnostics after validation and finalization succeed.
     */
    pub(super) fn commit_diagnostics(&mut self, diagnostics: &mut MotionDiagnostics) {
        if let Some(reusable) = self.active_diagnostics.take() {
            *diagnostics = reusable;
        }
        std::mem::swap(diagnostics, &mut self.staged_diagnostics);
    }

    /**
     * Recover active diagnostic storage when that primitive completes or faults.
     */
    pub(super) fn recycle_diagnostics(&mut self, diagnostics: &mut MotionDiagnostics) {
        self.staged_diagnostics.clear_prepared();
        self.movement.clear_velocity();
        if self.active_diagnostics.is_none() {
            diagnostics.clear_prepared();
            self.active_diagnostics = Some(std::mem::take(diagnostics));
        }
    }
}
