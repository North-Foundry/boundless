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
                        trim(
                            &mut current,
                            &mut next,
                            &geometry,
                            &blocks[index].path,
                            &blocks[index + 1].path,
                            index,
                            deviation_bound,
                        )?;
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
    original_left: &Geometry,
    original_right: &Geometry,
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
    let (left_start, left_end) = original_left.endpoints();
    let (right_start, right_end) = original_right.endpoints();
    let left_line = trimmed_arm(left_start, left_end, a, entry, bound)
        .ok_or(PlanningError::InvalidTransition { index })?;
    let right_line = trimmed_arm(right_start, right_end, exit, c, bound)
        .ok_or(PlanningError::InvalidTransition { index })?;
    left.path = left_line.into();
    right.path = right_line.into();
    Ok(())
}

/**
 * Retain an original affine direction on a shortened arm, scaled to the
 * represented residual ratio and checked against its exact attachment.
 */
fn trimmed_arm(
    original_start: &Position,
    original_end: &Position,
    start: &Position,
    target: &Position,
    geometric_bound: Scalar,
) -> Option<LinearPath> {
    if !original_start
        .axis_space()
        .is_compatible(original_end.axis_space())
        || !original_start
            .axis_space()
            .is_compatible(start.axis_space())
        || !start.axis_space().is_compatible(target.axis_space())
    {
        return None;
    }

    let (axis, dominant_component) = resolved_component(original_start, original_end)?;
    let residual_component = target.as_slice()[axis] - start.as_slice()[axis];
    let scale = residual_component / dominant_component;
    if !scale.is_finite() || !(0.0..1.0).contains(&scale) || scale == 0.0 {
        return None;
    }

    // Most axis-aligned trims are exact. Allocate a local displacement
    // only if subtracting the stored endpoints actually changed direction.
    let mut exact = true;
    let mut endpoint_residual = 0.0_f64;

    for axis in 0..start.as_slice().len() {
        let original_component = original_end.as_slice()[axis] - original_start.as_slice()[axis];
        let actual_component = target.as_slice()[axis] - start.as_slice()[axis];
        let local_component = original_component * scale;
        if !actual_component.is_finite()
            || !local_component.is_finite()
            || (original_component == 0.0) != (actual_component == 0.0)
            || (original_component != 0.0
                && (actual_component == 0.0
                    || actual_component.is_sign_negative()
                        != original_component.is_sign_negative()
                    || local_component == 0.0
                    || local_component.is_sign_negative() != original_component.is_sign_negative()))
        {
            return None;
        }
        let attachment = local_component.mul_add(1.0, start.as_slice()[axis]);
        if !attachment.is_finite() {
            return None;
        }
        let error = attachment - target.as_slice()[axis];
        let coordinate_scale = start.as_slice()[axis]
            .abs()
            .max(target.as_slice()[axis].abs())
            .max(local_component.abs());
        // Two represented attachments, a difference, a ratio, scaling and
        // final addition each round once. Reserve two extra units for the
        // dominant-axis conversion, independently of the geometric bound.
        let coordinate_roundoff =
            (8.0 * Scalar::EPSILON * coordinate_scale).max(Scalar::from_bits(1));
        if !error.is_finite() || error.abs() > coordinate_roundoff {
            return None;
        }
        endpoint_residual = endpoint_residual.hypot(error);

        exact &= local_component == actual_component;
    }
    if endpoint_residual > geometric_bound {
        return None;
    }
    if exact {
        LinearPath::new(start.clone(), target.clone()).ok()
    } else {
        let displacement = original_start
            .as_slice()
            .iter()
            .zip(original_end.as_slice())
            .map(|(&begin, &end)| (end - begin) * scale)
            .collect();
        LinearPath::with_local_displacement(start.clone(), target.clone(), displacement).ok()
    }
}

/**
 * Maximize the displacement relative to the endpoint magnitudes. Subtracting
 * large translated coordinates can lose more significant bits than a smaller
 * component near the origin. Subnormal spacing is constant below MIN_POSITIVE.
 */
fn resolved_component(start: &Position, end: &Position) -> Option<(usize, Scalar)> {
    let mut resolution = 0.0;
    let mut dominant_axis = None;
    let mut dominant_component: Scalar = 0.0;
    for (axis, (&begin, &end)) in start.as_slice().iter().zip(end.as_slice()).enumerate() {
        let component = end - begin;
        if !component.is_finite() {
            return None;
        }
        if component == 0.0 {
            continue;
        }
        let relative_span = component.abs() / begin.abs().max(end.abs()).max(Scalar::MIN_POSITIVE);
        if relative_span > resolution
            || (relative_span == resolution && component.abs() > dominant_component.abs())
        {
            resolution = relative_span;
            dominant_axis = Some(axis);
            dominant_component = component;
        }
    }
    Some((dominant_axis?, dominant_component))
}

/**
 * Recover progress using the best resolved displacement. Check the full residual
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
    let Some((axis, displacement)) = resolved_component(start, end) else {
        return false;
    };
    let t = (point.as_slice()[axis] - start.as_slice()[axis]) / displacement;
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
