use super::PlanningDiagnostics;

use boundless_math::Scalar;

use super::{
    LookAheadStrategy, MotionBlock, MotionBoundary, MotionFragment, MotionLaw, MotionPlan,
    MotionPlanner, PlanningError, PlanningSegment, junction,
};

impl MotionPlanner {
    /**
     * Plan a finite, nonempty sequence starting and ending at rest. Every
     * block keeps its geometry, feed, stop requirement and ordering.
     */
    pub fn plan_sequence(
        &self,
        blocks: &[MotionBlock],
        limits: &crate::AxisKinematicLimits,
        law: &dyn MotionLaw,
        strategy: &dyn LookAheadStrategy,
    ) -> Result<MotionPlan, PlanningError> {
        self.plan_sequence_with_boundaries(
            blocks,
            limits,
            law,
            strategy,
            MotionBoundary::velocity(0.0),
            MotionBoundary::velocity(0.0),
        )?
        .into_closed()
    }

    /**
     * Plan a finite sequence with exact physical initial and terminal path
     * velocities. The returned fragment is planning-only unless both ends
     * are at rest and it is converted with `into_closed`.
     */
    pub fn plan_sequence_with_boundaries(
        &self,
        blocks: &[MotionBlock],
        limits: &crate::AxisKinematicLimits,
        law: &dyn MotionLaw,
        strategy: &dyn LookAheadStrategy,
        initial: MotionBoundary,
        terminal: MotionBoundary,
    ) -> Result<MotionFragment, PlanningError> {
        self.plan_batch(blocks, limits, law, strategy, [initial, terminal], None)
    }

    /**
     * Collect local caps and strategy decisions while planning a closed batch.
     */
    pub fn plan_sequence_with_diagnostics(
        &self,
        blocks: &[MotionBlock],
        limits: &crate::AxisKinematicLimits,
        law: &dyn MotionLaw,
        strategy: &dyn LookAheadStrategy,
    ) -> Result<(MotionPlan, PlanningDiagnostics), PlanningError> {
        let mut report = PlanningDiagnostics {
            segments: Vec::with_capacity(blocks.len()),
            boundaries: Vec::with_capacity(blocks.len() + 1),
        };
        let fragment = self.plan_batch(
            blocks,
            limits,
            law,
            strategy,
            [MotionBoundary::default(); 2],
            Some(&mut report),
        )?;
        Ok((fragment.into_closed()?, report))
    }

    /**
     * Share a single set of cap, propagation and realized velocity checks
     * between closed, open and observed requests.
     */
    fn plan_batch(
        &self,
        blocks: &[MotionBlock],
        limits: &crate::AxisKinematicLimits,
        law: &dyn MotionLaw,
        strategy: &dyn LookAheadStrategy,
        [initial, terminal]: [MotionBoundary; 2],
        mut diagnostics: Option<&mut PlanningDiagnostics>,
    ) -> Result<MotionFragment, PlanningError> {
        if blocks.is_empty() {
            return Err(PlanningError::EmptySequence);
        }
        let zero_acceleration = law.guarantees_zero_boundary_acceleration();
        validate_boundary(initial, "initial", zero_acceleration)?;
        validate_boundary(terminal, "terminal", zero_acceleration)?;
        let mut segments: Vec<PlanningSegment> = Vec::with_capacity(blocks.len());
        let mut caps = vec![0.0; blocks.len() + 1];
        for (index, block) in blocks.iter().enumerate() {
            let previous = index.checked_sub(1).map(|i| (&blocks[i], &segments[i]));
            let (segment, speed, condition) =
                self.prepare_segment(block, limits, index, previous)?;
            caps[index] = condition.cap(caps[index], speed);
            if let Some(report) = diagnostics.as_deref_mut() {
                report.record_segment(block, &segment, speed, condition);
            }
            caps[index + 1] = if block.requires_stop() { 0.0 } else { speed };
            segments.push(segment);
        }
        check_boundary_cap(initial, caps[0], "initial")?;
        check_boundary_cap(terminal, caps[blocks.len()], "terminal")?;
        caps[0] = initial.velocity;
        caps[blocks.len()] = terminal.velocity;
        let speeds = match diagnostics {
            Some(report) => report.select(strategy, &segments, &caps, law)?,
            None => strategy.plan(&segments, &caps, law)?,
        };
        validate_boundaries(&speeds, &caps)?;
        if speeds[0] != initial.velocity {
            return Err(PlanningError::UnreachableBoundary {
                endpoint: "initial",
                velocity: initial.velocity,
            });
        }
        if speeds[blocks.len()] != terminal.velocity {
            return Err(PlanningError::UnreachableBoundary {
                endpoint: "terminal",
                velocity: terminal.velocity,
            });
        }
        let mut movements = Vec::with_capacity(blocks.len());
        let mut previous_exit = 0.0;
        for (index, (block, segment)) in blocks.iter().zip(segments).enumerate() {
            let (movement, [actual_entry, actual_exit]) = segment.fit(
                block,
                law,
                index,
                [speeds[index], speeds[index + 1]],
                zero_acceleration,
            )?;
            if index > 0 && speeds[index] > 0.0 {
                let previous = &blocks[index - 1].path;
                if (previous.curve().is_some() || block.path.curve().is_some())
                    && !junction::velocities_match(
                        previous,
                        previous_exit,
                        &block.path,
                        actual_entry,
                    )
                {
                    return Err(PlanningError::InvalidBoundary { index });
                }
            }
            previous_exit = actual_exit;
            movements.push(movement);
        }
        let plan = MotionPlan::assemble(movements, speeds)?;
        Ok(MotionFragment {
            plan,
            initial,
            terminal,
        })
    }
}

/**
 * Validate finite physical boundary values and reject unsupported acceleration.
 */
fn validate_boundary(
    boundary: MotionBoundary,
    endpoint: &'static str,
    zero_acceleration: bool,
) -> Result<(), PlanningError> {
    if !boundary.velocity.is_finite() || boundary.velocity < 0.0 {
        return Err(PlanningError::InvalidBoundaryVelocity {
            endpoint,
            value: boundary.velocity,
        });
    }
    if let Some(acceleration) = boundary.acceleration {
        if !acceleration.is_finite() {
            return Err(PlanningError::InvalidBoundaryAcceleration {
                endpoint,
                value: acceleration,
            });
        }
        if zero_acceleration && acceleration == 0.0 {
            return Ok(());
        }
        return Err(PlanningError::UnsupportedBoundaryAcceleration {
            endpoint,
            value: acceleration,
        });
    }
    Ok(())
}

/**
 * Reject a requested endpoint velocity above the feed and projected physical cap.
 */
fn check_boundary_cap(
    boundary: MotionBoundary,
    cap: Scalar,
    endpoint: &'static str,
) -> Result<(), PlanningError> {
    if boundary.velocity > cap {
        return Err(PlanningError::BoundaryExceedsCap {
            endpoint,
            velocity: boundary.velocity,
            cap,
        });
    }
    Ok(())
}

/**
 * Check external strategy output before indexing or invoking a generator.
 */
pub(super) fn validate_boundaries(speeds: &[Scalar], caps: &[Scalar]) -> Result<(), PlanningError> {
    if speeds.len() != caps.len() {
        return Err(PlanningError::BoundaryCount {
            expected: caps.len(),
            actual: speeds.len(),
        });
    }
    for (index, (&speed, &cap)) in speeds.iter().zip(caps).enumerate() {
        if !(0.0..=cap).contains(&speed) {
            return Err(PlanningError::InvalidBoundary { index });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Never let an external strategy override feed, stop or sign restrictions.
     */
    #[test]
    fn rejects_invalid_strategy_speeds() {
        let caps = [0.0, 1.0, 0.0];
        for (index, value) in [
            (0, Scalar::MIN_POSITIVE),
            (1, Scalar::NAN),
            (1, Scalar::INFINITY),
            (1, -1.0),
            (1, 1.0_f64.next_up()),
            (2, 1.0),
        ] {
            let mut speeds = caps;
            speeds[index] = value;
            assert_eq!(
                validate_boundaries(&speeds, &caps),
                Err(PlanningError::InvalidBoundary { index })
            );
        }
    }
}
