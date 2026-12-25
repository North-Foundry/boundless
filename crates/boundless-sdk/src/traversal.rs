//! Public configuration and observations for reactive traversal.

use crate::{CircularArc, LinearPath, PathElement};
use std::time::Duration;

/// Destination for a periodic retraction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RetractionDestination {
    /// Return all the way to the common start.
    Origin,
    /// Retreat a positive scalar distance in mm from the trigger, at most to origin.
    Distance(f64),
}

/// Action when a partial retraction cannot be stopped safely.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum InfeasibleRetractionPolicy {
    Fault,
    ReturnToOrigin,
}

/// Most recently accepted periodic retraction. Coordinates are scalar mm
/// measured from the start of this path, including any earlier segments.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RetractionStatus {
    pub trigger: f64,
    pub nominal: f64,
    pub effective: f64,
    pub fallback: bool,
    pub dwell_complete: bool,
}

/// Periodic retraction and dwell settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PeriodicRetractionConfig {
    pub destination: RetractionDestination,
    pub infeasible: InfeasibleRetractionPolicy,
    /// Positive duration of reactive travel between periodic returns.
    pub interval: Duration,
    /// Hold after confirmed settlement. Zero allows immediate resumption.
    pub dwell: Duration,
    /// Programmed return speed in path units per second.
    pub return_velocity: f64,
}

/// Settings for one reactive attempt. Speeds are finite magnitudes in mm/s.
/// Zero disables a reactive direction. Automatic return requires positive speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TraversalConfig {
    pub periodic: Option<PeriodicRetractionConfig>,
    /// Shared zero-based numerical input. A fresh value in [-1, 1] is
    /// required while running. Negative values retract and zero brakes.
    pub channel: usize,
    /// Positive per-attempt budget including reverse demand and stalls.
    /// Pause, programmed returns, settlement and dwell are excluded.
    pub max_duration: Duration,
    /// Full forward demand in path units per second.
    pub max_advance_velocity: f64,
    /// Full reverse demand in path units per second.
    pub max_retract_velocity: f64,
    /// Programmed return speed in path units per second.
    pub return_velocity: f64,
}

/// Current traversal reference phase.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TraversalPhase {
    #[default]
    Idle,
    Reactive,
    PeriodicReturning,
    Settling,
    Dwell,
    Returning,
    Completed,
}

/// Result of a reactive attempt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TraversalOutcome {
    ReachedEnd,
    TimedOut,
}

/// Generated reference state. A completed reference can still be waiting
/// for drive feedback. Check [`TraversalItemStatus::completed`] for success.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TraversalStatus {
    pub retraction: Option<RetractionStatus>,
    pub phase: TraversalPhase,
    pub outcome: Option<TraversalOutcome>,
    pub elapsed: Duration,
    pub periodic_elapsed: Duration,
    pub dwell_elapsed: Duration,
}

/// Geometry traversed in the declared order with the tracker's existing
/// internal joins and stops. All coordinates are absolute linear millimeters.
#[derive(Clone, Debug)]
pub enum TraversalPath {
    Line(LinearPath),
    Polyline(Vec<LinearPath>),
    Arc(CircularArc),
    Mixed(Vec<PathElement>),
}

/// One independent traversal and its attempt settings.
#[derive(Clone, Debug)]
pub struct TraversalItem {
    pub path: TraversalPath,
    pub config: TraversalConfig,
}

/// A nonempty ordered list of independent paths with a common origin.
/// Controller setup validates paths, ownership and the input channel. Each
/// item returns to rest at home before a handoff. Timed-out items go to the
/// back of the queue. Completed items are skipped permanently.
#[derive(Clone, Debug, Default)]
pub struct TraversalSequence {
    pub items: Vec<TraversalItem>,
}

/// Observation of one sequence item.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TraversalItemStatus {
    pub completed: bool,
    /// Saturating count of accepted attempts, including the current one.
    pub attempts: u64,
    /// Latest attempt, reset when the next retry starts.
    pub attempt: TraversalStatus,
}

/// Observation of a traversal sequence.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TraversalSequenceStatus {
    /// Zero-based index, retained on interruption. Empty before start and after success.
    pub active: Option<usize>,
    /// Number of endpoint successes confirmed at the common origin.
    pub completed: usize,
    /// Most recently settled attempt, including a timeout followed by retry.
    pub last_outcome: Option<TraversalOutcome>,
    /// One record per input item in original declaration order.
    pub items: Vec<TraversalItemStatus>,
}
