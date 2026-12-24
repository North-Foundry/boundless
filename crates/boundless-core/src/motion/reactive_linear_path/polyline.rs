//! Signed velocity control along a finite, contiguous polyline.

use std::time::Duration;

use boundless_math::Scalar;

use super::{PreparedLine, ReactivePathError};
use crate::{
    AxisKinematicLimit, AxisKinematicLimits, CursorError, LinearPath, MetricError, OnlineMotion,
    OnlineMotionError, OnlineMotionState, Path, PathLength, PathMetric, Position, Trajectory,
};

use crate::motion::online_motion::BoundedMotion;

/** The core's Euclidean policy for homogeneous linear or rotary axes. */
struct EuclideanMetric;

impl PathMetric for EuclideanMetric {
    fn affine_length(&self, line: &LinearPath) -> Result<PathLength, MetricError> {
        line.euclidean_length()
    }

    fn linear_length(
        &self,
        start: &Position,
        target: &Position,
    ) -> Result<PathLength, MetricError> {
        crate::euclidean_linear_length(start, target)
    }
}

/**
 * One run of exactly collinear, equally constrained segments.
 * Non-collinear or differently constrained neighbours are separate runs.
 */
#[derive(Clone, Copy, Debug)]
struct Run {
    first: usize,
    count: usize,
    length: Scalar,
    limits: AxisKinematicLimit,
}

/**
 * Reactive motion along an ordered contiguous polyline. The scalar coordinate
 * is cumulative Euclidean distance from the first point. All storage is
 * prepared during construction. A tick evaluates at most one run and never
 * crosses a direction-change junction. Collinear segments with identical
 * projected limits share a run when their lengths retain precision.
 *
 * At a junction between runs, reaching the boundary anchors the reference at
 * rest. On the first subsequent tick, a request pointing beyond that boundary
 * enters the adjacent run at rest. Other requests hold or reverse within the
 * current run. Consequently at most one junction is entered per tick.
 */
pub struct ReactivePolyline {
    trajectory: Trajectory,
    directions: Vec<Scalar>,
    local_ends: Vec<Scalar>,
    runs: Vec<Run>,
    active_run: usize,
    lower: Option<(usize, Scalar)>,
    tracker: BoundedMotion,
    positions: Vec<Scalar>,
    axes: Vec<OnlineMotionState>,
}

impl ReactivePolyline {
    /**
     * Validate and prepare an ordered sequence of contiguous nondegenerate
     * linear segments. Every segment uses the same axis space and limits.
     * Empty sequences, discontinuities, zero lengths, unsupported metrics and
     * unreachable limits are rejected before any motion can be evaluated.
     */
    pub fn new(
        segments: impl IntoIterator<Item = LinearPath>,
        limits: &AxisKinematicLimits,
    ) -> Result<Self, ReactivePathError> {
        let mut builder = Trajectory::builder(EuclideanMetric);
        for segment in segments {
            builder.push(segment)?;
        }
        let trajectory = builder.build()?;
        let dimension = trajectory.axis_space().dimension();
        let mut directions = Vec::with_capacity(dimension * trajectory.segments().len());
        let mut local_ends = Vec::with_capacity(trajectory.segments().len());
        let mut runs: Vec<Run> = Vec::new();
        for (index, segment) in trajectory.segments().iter().enumerate() {
            if segment.cumulative_start().next_up() >= segment.cumulative_end() {
                return Err(CursorError::CumulativeOrderingLost.into());
            }
            let path = segment.path().linear().ok_or(CursorError::NonAffinePath)?;
            let line = PreparedLine::new(path, limits)?;
            let length = line.length.value();
            if let Some(run) = runs.last_mut()
                && run.limits == line.limits
                // Split at rest if cumulative rounding would distort this leg.
                && ((run.length + length - run.length) - length).abs() <= 4. * Scalar::EPSILON * length
                && directions[(index - 1) * dimension..] == line.direction
            {
                let end = run.length + length;
                if !end.is_finite() || end <= run.length.next_up() {
                    return Err(CursorError::CumulativeOrderingLost.into());
                }
                run.count += 1;
                run.length = end;
                local_ends.push(end);
            } else {
                runs.push(Run {
                    first: index,
                    count: 1,
                    length,
                    limits: line.limits,
                });
                local_ends.push(length);
            }
            directions.extend_from_slice(&line.direction);
        }
        let run = runs[0];
        let tracker = BoundedMotion::new(OnlineMotion::new(0., run.limits)?, run.length);
        let positions = trajectory.start().as_slice().to_vec();
        let axes = positions
            .iter()
            .map(|&position| OnlineMotionState {
                position,
                velocity: 0.,
                acceleration: 0.,
            })
            .collect();
        Ok(Self {
            trajectory,
            directions,
            local_ends,
            runs,
            active_run: 0,
            lower: None,
            tracker,
            positions,
            axes,
        })
    }

    /**
     * Test participation during setup using the same projected directions
     * used for derivatives, including authoritative local displacements.
     */
    pub(in crate::motion) fn moves_axis(&self, index: usize) -> bool {
        self.directions
            .chunks_exact(self.axes.len())
            .any(|direction| direction[index] != 0.)
    }

    /**
     * Borrow checked knots when embedding lines in a longer path.
     */
    pub(in crate::motion) fn trajectory(&self) -> &Trajectory {
        &self.trajectory
    }

    /**
     * Test local rest before leaving the block. The published cumulative
     * distance can round to a boundary while the last run is still interior.
     */
    pub(in crate::motion) fn at_boundary(&self, forward: bool) -> bool {
        if forward {
            self.active_run + 1 == self.runs.len() && self.tracker.at_end()
        } else {
            self.active_run == 0 && self.tracker.at_start()
        }
    }

    /** Return total finite Euclidean travel and its coordinate unit. */
    pub fn length(&self) -> &PathLength {
        self.trajectory.length()
    }

    /**
     * Return cumulative distance from the overall start, signed scalar speed
     * and signed scalar acceleration.
     */
    pub fn state(&self) -> OnlineMotionState {
        let mut state = self.tracker.motion.state();
        let (index, progress) = self.locate(self.active_run, state);
        state.position = self.distance(index, progress);
        state
    }

    /** Borrow axis positions, velocities and accelerations in axis order. */
    pub fn axes(&self) -> &[OnlineMotionState] {
        &self.axes
    }

    /**
     * Return the selected original segment. At a shared junction the outgoing
     * segment is selected for forward motion and the incoming segment for
     * backward motion. At rest within a run the forward segment is selected.
     * At rest on a direction-change boundary the arriving run remains active
     * until a request enters the adjacent run.
     */
    pub fn active_segment(&self) -> usize {
        self.locate(self.active_run, self.tracker.motion.state()).0
    }

    /**
     * Restrict reverse travel by cumulative distance. Protected junctions
     * guarantee a stationary entry to any earlier run.
     */
    pub fn try_set_lower_bound(&mut self, target: Scalar) -> Result<(), ReactivePathError> {
        self.set_bound_from(0., target)
    }

    /**
     * Resolve knots in the caller's coordinate system before subtracting
     * a potentially large mixed-path offset. Invert the same segment map
     * used to publish distance, keeping the run's local length authoritative.
     */
    pub(in crate::motion) fn set_bound_from(
        &mut self,
        offset: Scalar,
        target: Scalar,
    ) -> Result<(), ReactivePathError> {
        let current = offset + self.state().position;
        if !(offset..=current).contains(&target) {
            return Err(ReactivePathError::InvalidLowerBound);
        }
        let (run, local) = if target == offset {
            (0, 0.)
        } else if target == current {
            (self.active_run, self.tracker.motion.state().position)
        } else {
            let segments = self.trajectory.segments();
            let index = segments.partition_point(|s| offset + s.cumulative_start() <= target) - 1;
            let run = self.runs.partition_point(|r| r.first <= index) - 1;
            let segment = &segments[index];
            let start = if index == self.runs[run].first {
                0.
            } else {
                self.local_ends[index - 1]
            };
            let end = self.local_ends[index];
            let knot = segment.cumulative_start();
            let local = if target == offset + knot {
                start
            } else {
                let delta = (target - offset) - knot;
                let span = segment.cumulative_end() - knot;
                let mut value = if span == end - start {
                    start + delta
                } else {
                    (delta / span).mul_add(end - start, start)
                };
                let publish = |v| offset + self.distance(index, (v - start) / (end - start));
                if publish(value) < target {
                    value = value.next_up();
                }
                if !(start < value && value < end && publish(value) >= target) {
                    return Err(OnlineMotionError::NumericalFailure.into());
                }
                value
            };
            (run, local)
        };
        if run == self.active_run {
            self.tracker.try_set_lower_bound(local)?;
        } else {
            self.tracker.clear_lower_bound();
        }
        self.lower = Some((run, local));
        Ok(())
    }

    /**
     * Test rest at the active lower limit, or the origin if unrestricted.
     * Local state distinguishes coincident or rounded global references.
     */
    pub fn at_lower_bound(&self) -> bool {
        self.active_run == self.lower.map_or(0, |(run, _)| run) && self.tracker.at_lower_bound()
    }

    /**
     * Remove the run restriction without moving the active reference.
     */
    pub fn clear_lower_bound(&mut self) {
        self.lower = None;
        self.tracker.clear_lower_bound();
    }

    /**
     * Evaluate one tick. Reversal brings derivatives to rest before changing
     * sign. Non-collinear junctions require an anchored rest and are entered
     * on a following tick. Requests beyond either overall endpoint hold. Errors
     * preserve the complete previous reference. This method never allocates.
     */
    pub fn tick(
        &mut self,
        request: Scalar,
        dt: Duration,
    ) -> Result<OnlineMotionState, ReactivePathError> {
        let mut run = self.active_run;
        let mut next = self.tracker;
        if next.at_end() && run + 1 < self.runs.len() && request > 0. {
            run += 1;
            next = self.enter(run, false)?;
        } else if next.at_start()
            && run > 0
            && request < 0.
            && self.lower.is_none_or(|(index, _)| run > index)
        {
            run -= 1;
            next = self.enter(run, true)?;
            if let Some((index, lower)) = self.lower
                && index == run
            {
                next.try_set_lower_bound(lower)?;
            }
        }
        next.advance::<false>(request, dt)?;
        let mut state = next.motion.state();
        if !next.contains_position() {
            return Err(OnlineMotionError::NumericalFailure.into());
        }
        let (segment, progress) = self.locate(run, state);
        let selected = &self.trajectory.segments()[segment];
        state.position = self.distance(segment, progress);
        selected.path().sample(progress, &mut self.positions)?;
        let dimension = self.positions.len();
        let direction = &self.directions[segment * dimension..(segment + 1) * dimension];
        for ((axis, &position), &component) in
            self.axes.iter_mut().zip(&self.positions).zip(direction)
        {
            *axis = OnlineMotionState {
                position,
                velocity: component * state.velocity,
                acceleration: component * state.acceleration,
            };
        }
        self.tracker = next;
        self.active_run = run;
        Ok(state)
    }

    /** Prepare a fresh stationary tracker at one end of a run. */
    fn enter(&self, index: usize, at_end: bool) -> Result<BoundedMotion, OnlineMotionError> {
        let run = self.runs[index];
        let position = if at_end { run.length } else { 0. };
        Ok(BoundedMotion::new(
            OnlineMotion::new(position, run.limits)?,
            run.length,
        ))
    }

    /** Keep braking and interpolation local even after a long preceding run. */
    fn locate(&self, run: usize, state: OnlineMotionState) -> (usize, Scalar) {
        let run = self.runs[run];
        let ends = &self.local_ends[run.first..run.first + run.count];
        let offset = ends[..run.count - 1].partition_point(|&end| {
            end < state.position || (end == state.position && state.velocity >= 0.)
        });
        let start = if offset == 0 { 0. } else { ends[offset - 1] };
        (
            run.first + offset,
            (state.position - start) / (ends[offset] - start),
        )
    }

    /** Publish the exact cumulative knots checked by the trajectory builder. */
    fn distance(&self, index: usize, progress: Scalar) -> Scalar {
        let segment = &self.trajectory.segments()[index];
        let start = segment.cumulative_start();
        let end = segment.cumulative_end();
        if progress == 1. {
            end
        } else {
            // Only a local endpoint may publish the terminal knot. A short
            // last segment can be smaller than a few ULPs of total travel.
            let distance = progress.mul_add(end - start, start);
            if distance == end && index + 1 == self.trajectory.segments().len() {
                end.next_down()
            } else {
                distance
            }
        }
    }
}
