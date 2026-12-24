//! Reversible travel on a sequence of programmed Cartesian lines and arcs.

use super::circular_path::is_linear_millimeter_space;
use crate::{
    AxisKinematicLimits, AxisUnit, CircularArc, CursorError, LinearPath, OnlineMotionError,
    OnlineMotionState, Path, PathLength, ReactiveCircularPath, ReactivePathError, ReactivePolyline,
};
use boundless_math::Scalar;
use std::time::Duration;

/// One immutable geometry in programming order.
#[derive(Clone, Debug)]
pub enum PathElement {
    Line(LinearPath),
    Arc(CircularArc),
}

enum Tracker {
    Lines(ReactivePolyline),
    Arc(ReactiveCircularPath),
}

struct Block {
    first: usize,
    offset: Scalar,
    tracker: Tracker,
}

impl Block {
    /** Publish local distance without rounding an interior point to a knot. */
    fn publish(&self, mut state: OnlineMotionState) -> OnlineMotionState {
        let length = match &self.tracker {
            Tracker::Lines(lines) => lines.length().value(),
            Tracker::Arc(arc) => arc.length().value(),
        };
        let end = self.offset + length;
        state.position = if state.position == 0. {
            self.offset
        } else if state.position == length {
            end
        } else {
            (self.offset + state.position).clamp(self.offset.next_up(), end.next_down())
        };
        state
    }

    /**
     * Test the requested exit against local state before adding any offset.
     */
    fn at_boundary(&self, forward: bool) -> bool {
        match &self.tracker {
            Tracker::Lines(lines) => lines.at_boundary(forward),
            Tracker::Arc(arc) => {
                let state = arc.state();
                let boundary = if forward { arc.length().value() } else { 0. };
                state.position == boundary && state.velocity == 0. && state.acceleration == 0.
            }
        }
    }
}

/**
 * A finite path of connected lines and circular arcs in millimeters.
 * Each block retains its own local distance for numerical precision.
 * The public coordinate is the sum of its offset and that distance.
 *
 * Consecutive lines follow [ReactivePolyline] junction rules. Every junction
 * involving an arc requires rest, including tangent joins. A full circle has
 * two distinct scalar endpoints. There is no wrapping.
 *
 * ```
 * use boundless_core::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc,
 *     LinearPath, PathElement, ReactiveGeometricPath};
 * use std::{time::Duration, f64::consts::FRAC_PI_2};
 * let xy = AxisSpace::builder().linear("X").linear("Y").build()?;
 * let line = LinearPath::new(xy.position([1., -1.])?, xy.position([1., 0.])?)?;
 * let arc = CircularArc::new(xy.position([0., 0.])?, [0, 1], 1., 0., FRAC_PI_2)?;
 * let bound = AxisKinematicLimit::new(Some(2.), Some(10.), None, Some(100.))?;
 * let limits = AxisKinematicLimits::new(xy, [bound; 2])?;
 * let mut path = ReactiveGeometricPath::new(
 *     [PathElement::Line(line), PathElement::Arc(arc)], &limits)?;
 * let state = path.tick(1., Duration::from_millis(1))?;
 * assert!(state.velocity > 0.);
 * assert_eq!(path.active_element(), 0);
 * # Ok::<(), Box<dyn std::error::Error>>(())
 * ```
 */
pub struct ReactiveGeometricPath {
    blocks: Vec<Block>,
    moving_axes: Vec<usize>,
    active: usize,
    lower_block: Option<usize>,
    length: PathLength,
}

impl ReactiveGeometricPath {
    /**
     * Validate every join exactly and allocate all trackers before execution.
     * Each original element must retain an interior global distance.
     */
    pub fn new(
        elements: impl IntoIterator<Item = PathElement>,
        limits: &AxisKinematicLimits,
    ) -> Result<Self, ReactivePathError> {
        let mut elements = elements.into_iter().enumerate().peekable();
        let mut blocks = Vec::new();
        let mut distance = 0.;
        let mut endpoint = vec![0.; limits.axis_space().dimension()];
        let mut arc_start = vec![0.; endpoint.len()];
        while let Some((first, element)) = elements.next() {
            let offset = distance;
            let tracker = match element {
                PathElement::Line(line) => {
                    let (start, _) = line.endpoints();
                    if !is_linear_millimeter_space(start) {
                        return Err(CursorError::IncompatibleUnits.into());
                    }
                    if first > 0 && start.as_slice() != endpoint {
                        return Err(CursorError::DisconnectedSegments.into());
                    }
                    let mut lines = vec![line];
                    while let Some((_, PathElement::Line(next))) =
                        elements.next_if(|(_, item)| matches!(item, PathElement::Line(_)))
                    {
                        lines.push(next);
                    }
                    let path = ReactivePolyline::new(lines, limits)?;
                    for segment in path.trajectory().segments() {
                        distance = checked_end(distance, offset + segment.cumulative_end())?;
                    }
                    endpoint.copy_from_slice(path.trajectory().target().as_slice());
                    Tracker::Lines(path)
                }
                PathElement::Arc(arc) => {
                    distance = checked_end(offset, offset + arc.length().value())?;
                    if first > 0 {
                        arc.sample(0., &mut arc_start)?;
                        if arc_start != endpoint {
                            return Err(CursorError::DisconnectedSegments.into());
                        }
                    }
                    arc.sample(1., &mut endpoint)?;
                    let path = ReactiveCircularPath::new(arc, limits)?;
                    Tracker::Arc(path)
                }
            };
            blocks.push(Block {
                first,
                offset,
                tracker,
            });
        }
        if blocks.is_empty() {
            return Err(CursorError::EmptyTrajectory.into());
        }
        let moving_axes = (0..endpoint.len())
            .filter(|&axis| {
                blocks.iter().any(|block| match &block.tracker {
                    Tracker::Lines(lines) => lines.moves_axis(axis),
                    Tracker::Arc(arc) => arc.plane().contains(&axis),
                })
            })
            .collect();
        Ok(Self {
            blocks,
            moving_axes,
            active: 0,
            lower_block: None,
            length: PathLength::new(distance, AxisUnit::Millimeters)?,
        })
    }

    /**
     * Borrow the ordered coordinate indices that move anywhere on this
     * path. The selection is fixed across all holds and reversals.
     */
    pub fn moving_axes(&self) -> &[usize] {
        &self.moving_axes
    }

    /**
     * Return total travel in millimeters.
     */
    pub fn length(&self) -> &PathLength {
        &self.length
    }

    /**
     * Return cumulative distance and signed derivatives.
     */
    pub fn state(&self) -> OnlineMotionState {
        let block = &self.blocks[self.active];
        let state = match &block.tracker {
            Tracker::Lines(lines) => lines.state(),
            Tracker::Arc(arc) => arc.state(),
        };
        block.publish(state)
    }

    /**
     * Borrow the active tracker references in the original axis order.
     */
    pub fn axes(&self) -> &[OnlineMotionState] {
        match &self.blocks[self.active].tracker {
            Tracker::Lines(lines) => lines.axes(),
            Tracker::Arc(arc) => arc.axes(),
        }
    }

    /**
     * Return the zero-based original element. At a mandatory stop the
     * arriving element remains selected until departure into its neighbor.
     */
    pub fn active_element(&self) -> usize {
        let block = &self.blocks[self.active];
        block.first
            + match &block.tracker {
                Tracker::Lines(lines) => lines.active_segment(),
                Tracker::Arc(_) => 0,
            }
    }

    /**
     * Bind one local tracker by global distance. Earlier blocks remain
     * parked at their ends, so their backward entry starts from rest.
     * Release any previous block only after the new tracker accepts.
     */
    pub fn try_set_lower_bound(&mut self, target: Scalar) -> Result<(), ReactivePathError> {
        let current = self.state().position;
        if !(0.0..=current).contains(&target) {
            return Err(ReactivePathError::InvalidLowerBound);
        }
        let index = self.blocks[..=self.active].partition_point(|b| b.offset <= target) - 1;
        let block = &mut self.blocks[index];
        // The published coordinate can hide sub-ULP local travel. Binding
        // the current distance must retain the actual local reference.
        let here = index == self.active && target == current;
        match &mut block.tracker {
            Tracker::Lines(lines) if here => lines.try_set_lower_bound(lines.state().position)?,
            Tracker::Lines(lines) => lines.set_bound_from(block.offset, target)?,
            Tracker::Arc(arc) if here => arc.try_set_lower_bound(arc.state().position)?,
            Tracker::Arc(arc) => {
                let mut local = target - block.offset;
                if block.offset + local < target {
                    local = local.next_up();
                }
                if local >= arc.length().value() || block.offset + local < target {
                    return Err(OnlineMotionError::NumericalFailure.into());
                }
                arc.try_set_lower_bound(local)?;
            }
        }
        if self.lower_block != Some(index) {
            self.clear_lower_bound();
            self.lower_block = Some(index);
        }
        Ok(())
    }

    /**
     * Test rest at the active lower limit, or the origin if unrestricted.
     * Local state distinguishes coincident or rounded global references.
     */
    pub fn at_lower_bound(&self) -> bool {
        self.active == self.lower_block.unwrap_or(0)
            && match &self.blocks[self.active].tracker {
                Tracker::Lines(lines) => lines.at_lower_bound(),
                Tracker::Arc(arc) => arc.at_lower_bound(),
            }
    }

    /**
     * Restore access to all blocks without resetting any geometric tracker.
     */
    pub fn clear_lower_bound(&mut self) {
        if let Some(index) = self.lower_block.take() {
            match &mut self.blocks[index].tracker {
                Tracker::Lines(lines) => lines.clear_lower_bound(),
                Tracker::Arc(arc) => arc.clear_lower_bound(),
            }
        }
    }

    /**
     * Advance one positive duration with a signed request in mm/s.
     * Inactive blocks ahead are parked at their start and those behind at
     * their end. Only a successful step from rest can change that partition.
     * One tick visits at most one new block and never reuses residual time.
     */
    pub fn tick(
        &mut self,
        request: Scalar,
        dt: Duration,
    ) -> Result<OnlineMotionState, ReactivePathError> {
        let mut index = self.active;
        let current = &self.blocks[index];
        if request > 0. && index + 1 < self.blocks.len() && current.at_boundary(true) {
            index += 1;
        } else if request < 0.
            && index > 0
            && self.lower_block != Some(index)
            && current.at_boundary(false)
        {
            index -= 1;
        }
        let block = &mut self.blocks[index];
        let state = match &mut block.tracker {
            Tracker::Lines(lines) => lines.tick(request, dt)?,
            Tracker::Arc(arc) => arc.tick(request, dt)?,
        };
        let state = block.publish(state);
        self.active = index;
        Ok(state)
    }
}

/**
 * Preserve strict ordering even for short elements after long travel.
 */
fn checked_end(start: Scalar, end: Scalar) -> Result<Scalar, CursorError> {
    if !end.is_finite() {
        return Err(CursorError::CumulativeLengthOverflow);
    }
    if start.next_up() >= end {
        return Err(CursorError::CumulativeOrderingLost);
    }
    Ok(end)
}
