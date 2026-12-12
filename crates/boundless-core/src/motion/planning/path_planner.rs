use super::{
    CornerAction, CornerDiagnostic, MotionBlock, PathControl, PathStrategy, PathTolerance,
    PlanningError, SegmentSource,
};
use crate::{Geometry, LinearPath, MotionError, Position};
use boundless_math::Scalar;

/// Immutable correspondence between programmed geometry and executable segments.
#[derive(Clone, Debug)]
pub struct GeometricPlan {
    programmed: Vec<MotionBlock>,
    segments: Vec<MotionBlock>,
    sources: Vec<SegmentSource>,
    diagnostics: Vec<CornerDiagnostic>,
}

impl GeometricPlan {
    /**
     * Borrow the unmodified requests, including endpoints, modes and feeds.
     */
    pub fn programmed(&self) -> &[MotionBlock] {
        &self.programmed
    }

    /**
     * Borrow the connected execution geometry in travel order.
     */
    pub fn segments(&self) -> &[MotionBlock] {
        &self.segments
    }

    /**
     * Return one attribution per effective segment.
     */
    pub fn sources(&self) -> &[SegmentSource] {
        &self.sources
    }

    /**
     * Inspect each original interior boundary in order.
     */
    pub fn diagnostics(&self) -> &[CornerDiagnostic] {
        &self.diagnostics
    }
}

/// Enforces permissions, connectivity, attribution and non-overlapping trims.
pub struct PathPlanner;

impl PathPlanner {
    /**
     * Resolve a finite motion-only batch. Split batches around opaque operations.
     * Each proposal sees the original geometry, independent of earlier decisions.
     */
    pub fn plan(
        blocks: &[MotionBlock],
        strategy: &dyn PathStrategy,
    ) -> Result<GeometricPlan, PlanningError> {
        if blocks.is_empty() {
            return Err(PlanningError::EmptySequence);
        }
        for (index, block) in blocks.iter().enumerate() {
            let (start, end) = block.path.endpoints();
            if start == end && block.path.linear().is_some() {
                return Err(PlanningError::ZeroLength);
            }
            if index > 0 {
                let previous = blocks[index - 1].path.endpoints().1;
                if !previous.axis_space().is_compatible(start.axis_space()) {
                    return Err(MotionError::IncompatibleAxisSpace.into());
                }
                if previous != start {
                    return Err(PlanningError::Disconnected { index });
                }
            }
        }
        let mut plan = GeometricPlan {
            programmed: blocks.to_vec(),
            segments: Vec::with_capacity(blocks.len()),
            sources: Vec::with_capacity(blocks.len()),
            diagnostics: Vec::with_capacity(blocks.len() - 1),
        };
        let mut current = blocks[0].clone();
        for index in 0..blocks.len() - 1 {
            let mut next = blocks[index + 1].clone();
            let mut transition = None;
            let diagnostic = if let Some(tolerance) = permission(&current, &next) {
                match strategy.transition(blocks, index, tolerance)? {
                    CornerAction::Preserve => CornerDiagnostic::Preserved,
                    CornerAction::Stop => {
                        current = current.stop_after();
                        CornerDiagnostic::Stopped
                    }
                    CornerAction::Fallback(reason) => CornerDiagnostic::Fallback(reason),
                    CornerAction::Replace {
                        geometry,
                        deviation_bound,
                        radius,
                    } => {
                        if !(0.0..=tolerance.value()).contains(&deviation_bound)
                            || radius.is_some_and(|r| !r.is_finite() || r <= 0.0)
                        {
                            return Err(PlanningError::InvalidTransition { index });
                        }
                        trim(&mut current, &mut next, &geometry, index, deviation_bound)?;
                        let feed = if current.feed.per_second() <= next.feed.per_second() {
                            current.feed
                        } else {
                            next.feed
                        };
                        transition = Some(MotionBlock::new(geometry, feed));
                        CornerDiagnostic::Blended {
                            radius,
                            deviation_bound,
                        }
                    }
                }
            } else {
                CornerDiagnostic::Protected
            };
            plan.diagnostics.push(diagnostic);
            plan.segments.push(current);
            plan.sources.push(SegmentSource::Block(index));
            if let Some(segment) = transition {
                plan.segments.push(segment);
                plan.sources.push(SegmentSource::Transition {
                    incoming: index,
                    outgoing: index + 1,
                });
            }
            current = next;
        }
        plan.segments.push(current);
        plan.sources.push(SegmentSource::Block(blocks.len() - 1));
        Ok(plan)
    }
}

/**
 * Distinguish an immutable point from a mandatory zero junction velocity.
 */
fn permission(left: &MotionBlock, right: &MotionBlock) -> Option<PathTolerance> {
    if left.protected || left.requires_stop() {
        return None;
    }
    match (left.path_control(), right.path_control()) {
        (PathControl::Blend { tolerance: a }, PathControl::Blend { tolerance: b }) => {
            Some(if a.value() <= b.value() { a } else { b })
        }
        _ => None,
    }
}

/**
 * Only linear arms admit trimming by replacing endpoints. Check against the
 * residual incoming arm, so two proposals cannot consume the same interval.
 */
fn trim(
    left: &mut MotionBlock,
    right: &mut MotionBlock,
    transition: &Geometry,
    index: usize,
    bound: Scalar,
) -> Result<(), PlanningError> {
    let (a, b) = left.path.endpoints();
    let c = right.path.endpoints().1;
    let (entry, exit) = transition.endpoints();
    if left.path.linear().is_none()
        || right.path.linear().is_none()
        || entry == exit
        || !interior(a, b, entry, bound)
        || !interior(b, c, exit, bound)
        || left.feed.unit().coordinate_unit() != right.feed.unit().coordinate_unit()
    {
        return Err(PlanningError::InvalidTransition { index });
    }
    left.path = LinearPath::new(a.clone(), entry.clone())?.into();
    right.path = LinearPath::new(exit.clone(), c.clone())?.into();
    Ok(())
}

/**
 * Recover progress using the largest displacement. Check the full residual
 * vector against both the declared bound and a coordinate roundoff allowance.
 */
fn interior(start: &Position, end: &Position, point: &Position, bound: Scalar) -> bool {
    if !start.axis_space().is_compatible(point.axis_space()) {
        return false;
    }
    let components = start
        .as_slice()
        .iter()
        .zip(end.as_slice())
        .zip(point.as_slice());
    let Some(((&a, &b), &p)) = components
        .clone()
        .max_by(|((a, b), _), ((c, d), _)| (*b - *a).abs().total_cmp(&(*d - *c).abs()))
    else {
        return false;
    };
    let t = (p - a) / (b - a);
    if !(t > 0.0 && t < 1.0) {
        return false;
    }
    let mut residual: Scalar = 0.0;
    for ((&a, &b), &p) in components {
        let error = (b - a).mul_add(t, a) - p;
        if !error.is_finite()
            || error.abs() > 64.0 * Scalar::EPSILON * a.abs().max(b.abs()).max((b - a).abs())
        {
            return false;
        }
        residual = residual.hypot(error);
    }
    residual <= bound
}
