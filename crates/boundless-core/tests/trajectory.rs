use std::time::Duration;

use boundless_core::{
    AxisSpace, AxisUnit, CursorBoundary, CursorError, LinearPath, PathLength, PathMetric,
    Trajectory, TrajectoryCursor,
};

#[path = "support/mod.rs"]
mod support;

use boundless_math::Scalar;
use support::EuclideanMetric;

/**
 * Create the two-axis space used by the right-angle route.
 */
fn xy_space() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
}

/**
 * Make a connected linear segment in the shared two-axis space.
 */
fn line(space: &AxisSpace, start: [Scalar; 2], target: [Scalar; 2]) -> LinearPath {
    LinearPath::new(
        space.position(start).unwrap(),
        space.position(target).unwrap(),
    )
    .unwrap()
}

/**
 * Build a 10 mm, 20 mm, 15 mm right-angle route for traversal tests.
 */
fn route() -> Trajectory {
    let space = xy_space();
    let mut builder = Trajectory::builder(EuclideanMetric);
    builder
        .push(line(&space, [0.0, 0.0], [10.0, 0.0]))
        .unwrap()
        .push(line(&space, [10.0, 0.0], [10.0, 20.0]))
        .unwrap()
        .push(line(&space, [10.0, 20.0], [25.0, 20.0]))
        .unwrap();
    builder.build().unwrap()
}

/**
 * Verify ordered metric segments and forward traversal across multiple
 * corners, retaining the final interior position in the waypoint list.
 */
#[test]
fn trajectory_cursor_crosses_multiple_segments_and_reports_final_position() {
    let trajectory = route();
    assert_eq!(trajectory.length().value(), 45.0);
    assert_eq!(trajectory.segments().len(), 3);
    assert_eq!(trajectory.segments()[0].cumulative_start(), 0.0);
    assert_eq!(trajectory.segments()[0].cumulative_end(), 10.0);
    assert_eq!(trajectory.segments()[1].cumulative_start(), 10.0);
    assert_eq!(trajectory.segments()[1].cumulative_end(), 30.0);

    let mut cursor = TrajectoryCursor::new(trajectory);
    let step = cursor
        .advance(9.0, &AxisUnit::Millimeters, Duration::from_secs(4))
        .unwrap();
    assert_eq!(step.position().as_slice(), [16.0, 20.0]);
    assert_eq!(cursor.distance(), 36.0);
    assert_eq!(cursor.progress(), 0.8);
    assert_eq!(cursor.active_segment(), 2);
    assert_eq!(step.boundary(), Some(CursorBoundary::Segment(2)));
    assert_eq!(
        step.waypoints(),
        [
            xy_space().position([10.0, 0.0]).unwrap(),
            xy_space().position([10.0, 20.0]).unwrap(),
            xy_space().position([16.0, 20.0]).unwrap(),
        ]
    );
    assert_eq!(step.consumed_time(), Duration::from_secs(4));
    assert_eq!(step.remaining_time(), Duration::ZERO);
}

/**
 * Verify a cursor can reverse through a joint and exact boundary ownership
 * follows the current direction of travel.
 */
#[test]
fn trajectory_cursor_reverses_across_joints_and_selects_directional_owner() {
    let mut cursor = TrajectoryCursor::new(route());
    cursor
        .advance(4.0, &AxisUnit::Millimeters, Duration::from_secs(3))
        .unwrap();
    assert_eq!(cursor.distance(), 12.0);
    assert_eq!(cursor.active_segment(), 1);
    assert_eq!(cursor.position().unwrap().as_slice(), [10.0, 2.0]);

    let reverse = cursor
        .advance(-5.0, &AxisUnit::Millimeters, Duration::from_secs(1))
        .unwrap();
    assert_eq!(cursor.distance(), 7.0);
    assert_eq!(cursor.active_segment(), 0);
    assert_eq!(reverse.position().as_slice(), [7.0, 0.0]);
    assert_eq!(
        reverse.waypoints(),
        [
            xy_space().position([10.0, 0.0]).unwrap(),
            xy_space().position([7.0, 0.0]).unwrap(),
        ]
    );

    cursor.reset();
    let joint = cursor
        .advance(10.0, &AxisUnit::Millimeters, Duration::from_secs(1))
        .unwrap();
    assert_eq!(joint.position().as_slice(), [10.0, 0.0]);
    assert_eq!(cursor.active_segment(), 1);
    assert_eq!(joint.boundary(), Some(CursorBoundary::Segment(1)));
    cursor
        .advance(-1.0, &AxisUnit::Millimeters, Duration::from_secs(1))
        .unwrap();
    assert_eq!(cursor.distance(), 9.0);
    assert_eq!(cursor.active_segment(), 0);
}

/**
 * Verify backward traversal crosses corners in reverse order and appends the
 * resulting interior position after the corners.
 */
#[test]
fn trajectory_cursor_reports_reverse_corners_in_travel_order() {
    let mut cursor = TrajectoryCursor::new(route());
    let endpoint = cursor
        .advance(100.0, &AxisUnit::Millimeters, Duration::from_secs(1))
        .unwrap();
    assert!(cursor.is_at_end());
    assert_eq!(endpoint.boundary(), Some(CursorBoundary::End));
    assert_eq!(endpoint.position().as_slice(), [25.0, 20.0]);
    assert_eq!(endpoint.consumed_time(), Duration::from_nanos(450_000_000));
    assert_eq!(endpoint.remaining_time(), Duration::from_nanos(550_000_000));

    let reverse = cursor
        .advance(-15.0, &AxisUnit::Millimeters, Duration::from_secs(2))
        .unwrap();
    assert_eq!(cursor.distance(), 15.0);
    assert_eq!(cursor.active_segment(), 1);
    assert_eq!(reverse.position().as_slice(), [10.0, 5.0]);
    assert_eq!(
        reverse.waypoints(),
        [
            xy_space().position([10.0, 20.0]).unwrap(),
            xy_space().position([10.0, 5.0]).unwrap(),
        ]
    );
}

/**
 * Verify holds preserve active segment and consume none of the advancement
 * budget; an outward tick at a terminal boundary also remains unused.
 */
#[test]
fn trajectory_cursor_holds_without_changing_segment_or_distance() {
    let mut cursor = TrajectoryCursor::new(route());
    cursor
        .advance(10.0, &AxisUnit::Millimeters, Duration::from_secs(1))
        .unwrap();
    let active = cursor.active_segment();
    let held = cursor
        .advance(0.0, &AxisUnit::Millimeters, Duration::from_secs(3))
        .unwrap();
    assert_eq!(cursor.active_segment(), active);
    assert_eq!(cursor.distance(), 10.0);
    assert!(held.waypoints().is_empty());
    assert_eq!(held.consumed_time(), Duration::ZERO);
    assert_eq!(held.remaining_time(), Duration::from_secs(3));

    let mut at_end = TrajectoryCursor::new(route());
    at_end
        .advance(100.0, &AxisUnit::Millimeters, Duration::from_secs(1))
        .unwrap();
    let outward = at_end
        .advance(2.0, &AxisUnit::Millimeters, Duration::from_secs(1))
        .unwrap();
    assert!(outward.waypoints().is_empty());
    assert_eq!(outward.consumed_time(), Duration::ZERO);
    assert_eq!(outward.remaining_time(), Duration::from_secs(1));
}

/**
 * Metric used to report a different declared length unit on consecutive
 * calls, validating trajectory-wide unit consistency.
 */
struct SwitchingUnitMetric(std::cell::Cell<usize>);

impl PathMetric for SwitchingUnitMetric {
    /**
     * Return a valid length while switching units after the first segment.
     */
    fn linear_length(
        &self,
        _start: &boundless_core::Position,
        _target: &boundless_core::Position,
    ) -> Result<PathLength, boundless_core::MetricError> {
        let call = self.0.get();
        self.0.set(call + 1);
        let unit = if call == 0 {
            AxisUnit::Millimeters
        } else {
            AxisUnit::Degrees
        };
        PathLength::new(1.0, unit)
    }
}

/**
 * Verify builder rejection of empty, discontinuous, incompatible, zero and
 * mixed-unit trajectories, without appending a rejected segment.
 */
#[test]
fn trajectory_builder_rejects_invalid_segment_sequences() {
    assert!(matches!(
        Trajectory::builder(EuclideanMetric).build(),
        Err(CursorError::EmptyTrajectory)
    ));
    let space = xy_space();
    let mut disconnected = Trajectory::builder(EuclideanMetric);
    disconnected
        .push(line(&space, [0.0, 0.0], [1.0, 0.0]))
        .unwrap();
    assert!(matches!(
        disconnected.push(line(&space, [2.0, 0.0], [3.0, 0.0])),
        Err(CursorError::DisconnectedSegments)
    ));
    assert_eq!(disconnected.build().unwrap().segments().len(), 1);

    let other_space = AxisSpace::builder()
        .linear("Y")
        .linear("X")
        .build()
        .unwrap();
    let mut incompatible = Trajectory::builder(EuclideanMetric);
    incompatible
        .push(line(&space, [0.0, 0.0], [1.0, 0.0]))
        .unwrap();
    assert!(matches!(
        incompatible.push(line(&other_space, [1.0, 0.0], [2.0, 0.0])),
        Err(CursorError::IncompatibleAxisSpace)
    ));

    let mut zero = Trajectory::builder(EuclideanMetric);
    assert!(matches!(
        zero.push(line(&space, [0.0, 0.0], [0.0, 0.0])),
        Err(CursorError::ZeroLengthSegment)
    ));

    let mut mixed_units = Trajectory::builder(SwitchingUnitMetric(std::cell::Cell::new(0)));
    mixed_units
        .push(line(&space, [0.0, 0.0], [1.0, 0.0]))
        .unwrap();
    assert!(matches!(
        mixed_units.push(line(&space, [1.0, 0.0], [2.0, 0.0])),
        Err(CursorError::IncompatibleUnits)
    ));
}

/**
 * Verify trajectory cursors support runtime-defined spaces with six axes.
 */
#[test]
fn trajectory_cursor_supports_six_dimensions() {
    let space = AxisSpace::builder()
        .linear("A")
        .linear("B")
        .linear("C")
        .linear("D")
        .linear("E")
        .linear("F")
        .build()
        .unwrap();
    let path = LinearPath::new(
        space.position(vec![0.0; 6]).unwrap(),
        space.position(vec![6.0; 6]).unwrap(),
    )
    .unwrap();
    let mut builder = Trajectory::builder(EuclideanMetric);
    builder.push(path).unwrap();
    let mut cursor = TrajectoryCursor::new(builder.build().unwrap());
    let step = cursor
        .advance(1.0, &AxisUnit::Millimeters, Duration::from_millis(100))
        .unwrap();
    assert_eq!(step.position().as_slice().len(), 6);
    assert!(
        step.position()
            .as_slice()
            .iter()
            .all(|coordinate| *coordinate > 0.0)
    );
}
