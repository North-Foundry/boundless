use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};
use std::time::Duration;

use boundless_core::{
    AxisSpace, AxisUnit, CursorBoundary, CursorError, LinearPath, MotionError, Path, PathCursor,
    PathLength, PathMetric, Position,
};

#[path = "support/mod.rs"]
mod support;

use boundless_math::Scalar;
use support::EuclideanMetric;

/**
 * Create a one-axis linear millimeter space for path cursor checks.
 */
fn x_space() -> AxisSpace {
    AxisSpace::builder().linear("X").build().unwrap()
}

/**
 * Construct a line with endpoints bound to a shared space.
 */
fn line(space: &AxisSpace, start: Scalar, target: Scalar) -> LinearPath {
    LinearPath::new(
        space.position([start]).unwrap(),
        space.position([target]).unwrap(),
    )
    .unwrap()
}

/**
 * Confirm a tick can move forward, reverse on the next tick, and hold without
 * spending advancement time. Interior waypoints include the tick endpoint.
 */
#[test]
fn path_cursor_reverses_and_holds_across_ticks() {
    let space = x_space();
    let mut cursor = PathCursor::new(line(&space, 0.0, 10.0), EuclideanMetric).unwrap();
    let forward = cursor
        .advance(2.0, &AxisUnit::Millimeters, Duration::from_secs(2))
        .unwrap();
    assert_eq!(cursor.distance(), 4.0);
    assert_eq!(cursor.progress(), 0.4);
    assert_eq!(forward.position().as_slice(), [4.0]);
    assert_eq!(forward.waypoints(), [space.position([4.0]).unwrap()]);
    assert_eq!(forward.boundary(), None);
    assert_eq!(forward.available_time(), Duration::from_secs(2));
    assert_eq!(forward.consumed_time(), Duration::from_secs(2));
    assert_eq!(forward.remaining_time(), Duration::ZERO);

    let reverse = cursor
        .advance(-3.0, &AxisUnit::Millimeters, Duration::from_secs(1))
        .unwrap();
    assert_eq!(cursor.distance(), 1.0);
    assert_eq!(reverse.position().as_slice(), [1.0]);
    assert_eq!(reverse.waypoints(), [space.position([1.0]).unwrap()]);

    let hold = cursor
        .advance(0.0, &AxisUnit::Millimeters, Duration::from_secs(5))
        .unwrap();
    assert_eq!(hold.position().as_slice(), [1.0]);
    assert!(hold.waypoints().is_empty());
    assert_eq!(hold.consumed_time(), Duration::ZERO);
    assert_eq!(hold.remaining_time(), Duration::from_secs(5));
}

/**
 * Verify exact terminal positions, upward-rounded boundary time, and unused
 * budget when an oversized tick reaches the end.
 */
#[test]
fn path_cursor_reports_exact_boundary_budget_and_stays_at_terminal() {
    let space = x_space();
    let mut cursor = PathCursor::new(line(&space, 0.0, 10.0), EuclideanMetric).unwrap();
    let step = cursor
        .advance(3.0, &AxisUnit::Millimeters, Duration::from_secs(4))
        .unwrap();
    assert_eq!(step.position().as_slice(), [10.0]);
    assert_eq!(step.boundary(), Some(CursorBoundary::End));
    assert_eq!(step.consumed_time(), Duration::from_nanos(3_333_333_334));
    assert_eq!(step.remaining_time(), Duration::from_nanos(666_666_666));
    assert_eq!(step.waypoints(), [space.position([10.0]).unwrap()]);
    assert!(cursor.is_at_end());

    let outward = cursor
        .advance(1.0, &AxisUnit::Millimeters, Duration::from_millis(20))
        .unwrap();
    assert_eq!(outward.position().as_slice(), [10.0]);
    assert_eq!(outward.boundary(), None);
    assert_eq!(outward.consumed_time(), Duration::ZERO);
    assert_eq!(outward.remaining_time(), Duration::from_millis(20));
    assert!(outward.waypoints().is_empty());
}

/**
 * Confirm very large speed and tick products reach a finite boundary through
 * the exact duration comparison without overflowing intermediate distance.
 */
#[test]
fn path_cursor_handles_large_speed_and_reaches_start_in_reverse() {
    let space = x_space();
    let mut cursor = PathCursor::new(line(&space, 0.0, 10.0), EuclideanMetric).unwrap();
    let end = cursor
        .advance(Scalar::MAX, &AxisUnit::Millimeters, Duration::from_secs(5))
        .unwrap();
    assert_eq!(end.position().as_slice(), [10.0]);
    assert_eq!(end.boundary(), Some(CursorBoundary::End));
    assert_eq!(end.consumed_time(), Duration::from_nanos(1));
    let start = cursor
        .advance(-Scalar::MAX, &AxisUnit::Millimeters, Duration::from_secs(2))
        .unwrap();
    assert_eq!(start.position().as_slice(), [0.0]);
    assert_eq!(start.boundary(), Some(CursorBoundary::Start));
    assert_eq!(start.waypoints(), [space.position([0.0]).unwrap()]);
    assert!(cursor.is_at_start());
}

/**
 * Path implementation used to make an interior sample fail after valid
 * endpoint validation, exercising transactional cursor updates.
 */
struct FailingInteriorPath {
    space: AxisSpace,
    fail: Arc<AtomicBool>,
}

impl Path for FailingInteriorPath {
    /**
     * Return this path's stable one-axis space.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.space
    }

    /**
     * Declare affine geometry and fail only after constructor endpoint checks.
     */
    fn has_linear_progress(&self) -> bool {
        true
    }

    /**
     * Sample a line or return an intentional extension error at interior time.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        if self.fail.load(Ordering::Relaxed) && progress > 0.0 && progress < 1.0 {
            return Err(MotionError::InvalidProgress(progress));
        }
        output[0] = 10.0 * progress;
        Ok(())
    }
}

/**
 * Verify a failed final sample leaves distance and position unchanged.
 */
#[test]
fn path_cursor_commits_distance_only_after_sampling_succeeds() {
    let fail = Arc::new(AtomicBool::new(false));
    let mut cursor = PathCursor::new(
        FailingInteriorPath {
            space: x_space(),
            fail: Arc::clone(&fail),
        },
        EuclideanMetric,
    )
    .unwrap();
    fail.store(true, Ordering::Relaxed);
    assert!(matches!(
        cursor.advance(1.0, &AxisUnit::Millimeters, Duration::from_secs(1)),
        Err(CursorError::Motion(MotionError::InvalidProgress(_)))
    ));
    assert_eq!(cursor.distance(), 0.0);
    assert_eq!(cursor.position().unwrap().as_slice(), [0.0]);
}

/**
 * Verify zero-length paths are stationary at coincident boundaries and bad
 * units or non-finite speeds are rejected.
 */
#[test]
fn path_cursor_defines_zero_length_and_validates_ticks() {
    let space = x_space();
    let mut stationary = PathCursor::new(line(&space, 2.0, 2.0), EuclideanMetric).unwrap();
    assert_eq!(stationary.length().value(), 0.0);
    assert!(stationary.is_at_start());
    assert!(stationary.is_at_end());
    let hold = stationary
        .advance(100.0, &AxisUnit::Millimeters, Duration::from_secs(10))
        .unwrap();
    assert_eq!(hold.boundary(), Some(CursorBoundary::Coincident));
    assert!(hold.waypoints().is_empty());
    assert_eq!(hold.consumed_time(), Duration::ZERO);
    assert_eq!(hold.remaining_time(), Duration::from_secs(10));

    let mut moving = PathCursor::new(line(&space, 0.0, 1.0), EuclideanMetric).unwrap();
    assert!(matches!(
        moving.advance(1.0, &AxisUnit::Degrees, Duration::from_secs(1)),
        Err(CursorError::UnitMismatch { .. })
    ));
    assert!(matches!(
        moving.advance(Scalar::NAN, &AxisUnit::Millimeters, Duration::from_secs(1)),
        Err(CursorError::InvalidVelocity(_))
    ));
    assert_eq!(moving.distance(), 0.0);
}

/**
 * Metric returning a fixed length to exercise inconsistent zero and
 * stationary metric results.
 */
struct FixedMetric(Scalar);

impl PathMetric for FixedMetric {
    /**
     * Return the configured test length in millimeters.
     */
    fn linear_length(
        &self,
        _start: &Position,
        _target: &Position,
    ) -> Result<PathLength, boundless_core::MetricError> {
        PathLength::new(self.0, AxisUnit::Millimeters)
    }
}

/**
 * Verify zero metric length cannot hide distinct endpoints and positive
 * metric length cannot make identical endpoints move.
 */
#[test]
fn path_cursor_rejects_metric_endpoint_inconsistency() {
    let space = x_space();
    assert!(matches!(
        PathCursor::new(line(&space, 0.0, 1.0), FixedMetric(0.0)),
        Err(CursorError::InvalidZeroLengthPath)
    ));
    assert!(matches!(
        PathCursor::new(line(&space, 2.0, 2.0), FixedMetric(1.0)),
        Err(CursorError::InvalidStationaryLength)
    ));
}

/**
 * Verify that distance-based motion rejects paths without affine progress.
 */
#[test]
fn path_cursor_rejects_non_affine_geometry() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let path = CurvedPath { space };
    assert!(matches!(
        PathCursor::new(path, EuclideanMetric),
        Err(CursorError::NonAffinePath)
    ));
}

/**
 * A path whose coordinates vary nonlinearly with progress.
 */
struct CurvedPath {
    space: AxisSpace,
}

impl Path for CurvedPath {
    /**
     * Return the path's axis definitions.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.space
    }

    /**
     * Sample a parabola; it deliberately does not declare affine progress.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        output[0] = progress;
        output[1] = progress * progress;
        Ok(())
    }
}
