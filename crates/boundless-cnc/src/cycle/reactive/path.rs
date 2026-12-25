//! Resolve a finite path into machine slots before cyclic execution.

use super::{Generator, Reactive, Sample};
use crate::{
    Axis, AxisOwnership, DriveState, Error, Execution, Feedback, Setpoint, machine::MAX_AXES,
};
use boundless_runtime::{
    AxisKinematicLimits, CircularArc, LinearPath, OnlineMotionState, PathElement,
    ReactiveCircularPath, ReactiveGeometricPath, ReactiveLinearPath, ReactivePathError,
    ReactivePolyline,
};
use std::time::Duration;

pub(crate) type ReactivePath = Reactive<MappedPath>;

enum Tracker {
    Line(ReactiveLinearPath),
    Polyline(ReactivePolyline),
    Arc(ReactiveCircularPath),
    Mixed(ReactiveGeometricPath),
}

pub(crate) struct MappedPath {
    tracker: Tracker,
    pub(super) machine: Box<[String]>,
    pub(super) length: f64,
    slots: [usize; MAX_AXES],
}

/**
 * Commanded location while active, superseded by terminal lifecycle states.
 * A stationary reference can precede physical feedback settling.
 */
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PathStatus {
    Moving,
    Interior,
    Initial,
    Final,
    Stopped,
    Faulted,
}

impl ReactivePath {
    /**
     * Scatter a validated geometry endpoint into the next setup reference.
     * Held axes retain their previous commands.
     */
    pub(crate) fn project_end(&self, end: &[f64], sample: &mut Sample) -> Result<(), Error> {
        if end.len() > MAX_AXES || end.iter().any(|v| !v.is_finite()) {
            return Err(Error::Configuration);
        }
        for (i, &position) in end.iter().enumerate() {
            let slot = self.motion.slots[i];
            if self.ownership.owns(slot) {
                sample.command[slot] = Setpoint {
                    position,
                    velocity: 0.,
                };
                sample.feedback[slot].position = position;
                sample.feedback[slot].velocity = 0.;
            }
        }
        Ok(())
    }

    /** Copy the primed tracker for untimed benchmark diagnostics. */
    pub(crate) fn benchmark_tracker(&self) -> Option<ReactiveLinearPath> {
        let Tracker::Line(line) = &self.motion.tracker else {
            return None;
        };
        Some(line.clone())
    }

    /**
     * Match path coordinates by exact machine ID. The caller must certify
     * the selected machine axes and their units for direct coordinated
     * control, including compatibility with all stationary axes.
     */
    pub(crate) fn on_line(
        axes: &[Axis],
        path: LinearPath,
        limits: &AxisKinematicLimits,
        period: Duration,
        sample: &Sample,
        compatible: impl FnOnce(AxisOwnership) -> bool,
    ) -> Result<Self, Error> {
        let line = ReactiveLinearPath::new(path, limits).map_err(|_| Error::Configuration)?;
        Self::bind(
            axes,
            Tracker::Line(line),
            limits,
            period,
            sample,
            compatible,
        )
    }

    /**
     * Prepare contiguous segments before the worker takes ownership.
     * Each path coordinate retains its machine slot across every turn.
     */
    pub(crate) fn on_polyline(
        axes: &[Axis],
        segments: impl IntoIterator<Item = LinearPath>,
        limits: &AxisKinematicLimits,
        period: Duration,
        sample: &Sample,
        compatible: impl FnOnce(AxisOwnership) -> bool,
    ) -> Result<Self, Error> {
        let path = ReactivePolyline::new(segments, limits).map_err(|_| Error::Configuration)?;
        Self::bind(
            axes,
            Tracker::Polyline(path),
            limits,
            period,
            sample,
            compatible,
        )
    }

    /**
     * Bind only the moving plane. The caller must certify direct millimeter
     * coordinates and physical derivative limits for the resolved drives.
     */
    pub(crate) fn on_arc(
        axes: &[Axis],
        arc: CircularArc,
        limits: &AxisKinematicLimits,
        period: Duration,
        sample: &Sample,
        compatible: impl FnOnce(AxisOwnership) -> bool,
    ) -> Result<Self, Error> {
        let path = ReactiveCircularPath::new(arc, limits).map_err(|_| Error::Configuration)?;
        Self::bind(axes, Tracker::Arc(path), limits, period, sample, compatible)
    }

    /**
     * Prepare one reversible source for the full program. The caller must
     * certify direct Cartesian millimeter mapping and drive limits for every
     * line and circular plane, including those entered only on later ticks.
     */
    pub(crate) fn on_geometric_path(
        axes: &[Axis],
        elements: impl IntoIterator<Item = PathElement>,
        limits: &AxisKinematicLimits,
        period: Duration,
        sample: &Sample,
        compatible: impl FnOnce(AxisOwnership) -> bool,
    ) -> Result<Self, Error> {
        let path =
            ReactiveGeometricPath::new(elements, limits).map_err(|_| Error::Configuration)?;
        Self::bind(
            axes,
            Tracker::Mixed(path),
            limits,
            period,
            sample,
            compatible,
        )
    }

    /**
     * Return the original segment index, including while held at a vertex.
     */
    pub(crate) fn active_segment(&self) -> usize {
        match &self.motion.tracker {
            Tracker::Line(_) | Tracker::Arc(_) => 0,
            Tracker::Polyline(path) => path.active_segment(),
            Tracker::Mixed(path) => path.active_element(),
        }
    }

    /**
     * Validate the stationary references and certify the fixed machine mapping.
     */
    fn bind(
        axes: &[Axis],
        tracker: Tracker,
        limits: &AxisKinematicLimits,
        period: Duration,
        sample: &Sample,
        compatible: impl FnOnce(AxisOwnership) -> bool,
    ) -> Result<Self, Error> {
        let space = limits.axis_space();
        if period.is_zero()
            || axes.len() > MAX_AXES
            || space.dimension() > axes.len()
            || axes.iter().enumerate().any(|(i, axis)| {
                axis.id.trim().is_empty() || axes[..i].iter().any(|other| other.id == axis.id)
            })
        {
            return Err(Error::Configuration);
        }
        let (initial, length) = match &tracker {
            Tracker::Line(path) => (path.axes(), path.length().value()),
            Tracker::Polyline(path) => (path.axes(), path.length().value()),
            Tracker::Arc(path) => (path.axes(), path.length().value()),
            Tracker::Mixed(path) => (path.axes(), path.length().value()),
        };
        let mut slots = [0; MAX_AXES];
        for (i, axis) in space.axes().iter().enumerate() {
            let slot = axes
                .iter()
                .position(|machine| machine.id == axis.name())
                .ok_or(Error::Configuration)?;
            if sample.command[slot].position != initial[i].position {
                return Err(Error::Configuration);
            }
            slots[i] = slot;
        }
        let ownership = match &tracker {
            Tracker::Arc(path) => AxisOwnership::new(axes.len(), &path.plane().map(|i| slots[i])),
            Tracker::Mixed(path) => {
                let mut selected = [0; MAX_AXES];
                let moving = path.moving_axes();
                for (slot, &index) in selected.iter_mut().zip(moving) {
                    *slot = slots[index];
                }
                AxisOwnership::new(axes.len(), &selected[..moving.len()])
            }
            _ => AxisOwnership::new(axes.len(), &slots[..space.dimension()]),
        }
        .map_err(|_| Error::Configuration)?;
        let source = Self::seed(
            MappedPath {
                tracker,
                machine: axes.iter().map(|axis| axis.id.clone()).collect(),
                slots,
                length,
            },
            ownership,
            period,
            sample,
        );
        if !source.ready(sample) || !compatible(ownership) {
            return Err(Error::Configuration);
        }
        Ok(source)
    }

    /** Test exact scalar endpoints only after both derivatives vanish. */
    pub(crate) fn path_status(&self) -> PathStatus {
        let reference = self.motion.state();
        match self.state {
            Execution::Stopped | Execution::Completed => PathStatus::Stopped,
            Execution::Faulted => PathStatus::Faulted,
            _ if reference.velocity != 0. || reference.acceleration != 0. => PathStatus::Moving,
            _ if reference.position == 0. => PathStatus::Initial,
            _ if reference.position == self.motion.length => PathStatus::Final,
            _ => PathStatus::Interior,
        }
    }
}

impl MappedPath {
    /** Restrict travel on the original prepared geometry. */
    pub(super) fn try_set_lower_bound(&mut self, target: f64) -> Result<(), ReactivePathError> {
        match &mut self.tracker {
            Tracker::Line(path) => path.try_set_lower_bound(target),
            Tracker::Polyline(path) => path.try_set_lower_bound(target),
            Tracker::Arc(path) => path.try_set_lower_bound(target),
            Tracker::Mixed(path) => path.try_set_lower_bound(target),
        }
    }

    /** Restore unrestricted reverse travel without resetting the tracker. */
    pub(super) fn clear_lower_bound(&mut self) {
        match &mut self.tracker {
            Tracker::Line(path) => path.clear_lower_bound(),
            Tracker::Polyline(path) => path.clear_lower_bound(),
            Tracker::Arc(path) => path.clear_lower_bound(),
            Tracker::Mixed(path) => path.clear_lower_bound(),
        }
    }

    /** Require the correct local run and a stationary scalar reference. */
    pub(super) fn at_lower_bound(&self) -> bool {
        match &self.tracker {
            Tracker::Line(path) => path.at_lower_bound(),
            Tracker::Polyline(path) => path.at_lower_bound(),
            Tracker::Arc(path) => path.at_lower_bound(),
            Tracker::Mixed(path) => path.at_lower_bound(),
        }
    }
}

impl Generator for MappedPath {
    /** Use path derivatives even if a particular axis never moves. */
    fn state(&self) -> OnlineMotionState {
        match &self.tracker {
            Tracker::Line(path) => path.state(),
            Tracker::Polyline(path) => path.state(),
            Tracker::Arc(path) => path.state(),
            Tracker::Mixed(path) => path.state(),
        }
    }

    /** Resume preserves progress. A new run requires the original start. */
    fn accepts_start(&self, feedback: &[Feedback]) -> bool {
        self.state().position == 0.
            && feedback
                .iter()
                .all(|drive| drive.state == DriveState::Enabled && drive.velocity == 0.)
    }

    /** Scatter a single synchronized evaluation into the retained batch. */
    fn advance(
        &mut self,
        target: f64,
        period: Duration,
        commands: &mut [Setpoint; MAX_AXES],
    ) -> Result<(), &'static str> {
        let mut write = |i: usize, axis: &OnlineMotionState| {
            commands[self.slots[i]] = Setpoint {
                position: axis.position,
                velocity: axis.velocity,
            };
        };
        let axes = match &mut self.tracker {
            Tracker::Arc(path) => {
                path.tick(target, period)
                    .map_err(|_| "REACTIVE_PATH_FAILURE")?;
                for i in path.plane() {
                    write(i, &path.axes()[i]);
                }
                return Ok(());
            }
            Tracker::Mixed(path) => {
                path.tick(target, period)
                    .map_err(|_| "REACTIVE_PATH_FAILURE")?;
                for &i in path.moving_axes() {
                    write(i, &path.axes()[i]);
                }
                return Ok(());
            }
            Tracker::Line(path) => path.tick(target, period).map(|_| path.axes()),
            Tracker::Polyline(path) => path.tick(target, period).map(|_| path.axes()),
        }
        .map_err(|_| "REACTIVE_PATH_FAILURE")?;
        for (i, axis) in axes.iter().enumerate() {
            write(i, axis);
        }
        Ok(())
    }
}
