use std::time::Duration;

use boundless_core::{
    AxisSpace, AxisUnit, CursorBoundary, LinearPath, MetricError, PathCursor, PathLength,
    PathMetric, Position, Trajectory, TrajectoryCursor,
};

#[path = "support/mod.rs"]
mod support;

use support::EuclideanMetric;

/**
 * Round a boundary reached at a positive subnanosecond time up to one nanosecond.
 */
#[test]
fn subnormal_distance_remains_a_positive_time_move() {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    let start = axes.position([0.0]).unwrap();
    let endpoint = axes.position([f64::from_bits(1)]).unwrap();
    let path = LinearPath::new(start.clone(), endpoint.clone()).unwrap();
    let mut cursor = PathCursor::new(path, EuclideanMetric).unwrap();
    let velocity = f64::MAX;

    let budget = Duration::MAX;
    let forward = cursor
        .advance(velocity, &AxisUnit::Millimeters, budget)
        .unwrap();
    assert_eq!(forward.position(), &endpoint);
    assert_eq!(forward.boundary(), Some(CursorBoundary::End));
    assert_eq!(forward.consumed_time(), Duration::from_nanos(1));
    assert_eq!(forward.remaining_time(), budget - Duration::from_nanos(1));

    let reverse = cursor
        .advance(-velocity, &AxisUnit::Millimeters, budget)
        .unwrap();
    assert_eq!(reverse.position(), &start);
    assert_eq!(reverse.boundary(), Some(CursorBoundary::Start));
    assert_eq!(reverse.consumed_time(), Duration::from_nanos(1));
}

struct UnevenLengths;

impl PathMetric for UnevenLengths {
    /**
     * Give the middle segment a distance changed by cumulative binary64 rounding.
     */
    fn linear_length(
        &self,
        start: &Position,
        _target: &Position,
    ) -> Result<PathLength, MetricError> {
        let value = match start.as_slice()[0] {
            0.0 => 8_000_000_000_000_000.0,
            1.0 => 1.25,
            _ => 2.0,
        };
        PathLength::new(value, AxisUnit::Millimeters)
    }
}

/**
 * Preserve an exact corner even when a cumulative interval rounds to a different width.
 */
#[test]
fn reverse_boundary_preserves_exact_corner_after_cumulative_rounding() {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    let position = |value| axes.position([value]).unwrap();
    let mut builder = Trajectory::builder(UnevenLengths);
    for start in [0.0, 1.0, 2.0] {
        builder
            .push(LinearPath::new(position(start), position(start + 1.0)).unwrap())
            .unwrap();
    }
    let trajectory = builder.build().unwrap();
    let middle = &trajectory.segments()[1];
    assert_eq!(middle.length().value(), 1.25);
    assert_eq!(middle.cumulative_end() - middle.cumulative_start(), 1.0);

    let mut cursor = TrajectoryCursor::new(trajectory);
    let forward = cursor
        .advance(
            8_000_000_000_000_000.0,
            &AxisUnit::Millimeters,
            Duration::from_secs(2),
        )
        .unwrap();
    assert_eq!(forward.position(), &position(3.0));
    let reverse = cursor
        .advance(-2.0, &AxisUnit::Millimeters, Duration::from_secs(1))
        .unwrap();
    assert_eq!(reverse.position(), &position(2.0));
    assert_eq!(cursor.active_segment(), 1);
    assert_eq!(reverse.boundary(), Some(CursorBoundary::Segment(1)));
    assert_eq!(reverse.waypoints(), &[position(2.0)]);

    let held = cursor
        .advance(10.0, &AxisUnit::Millimeters, Duration::ZERO)
        .unwrap();
    assert_eq!(held.position(), &position(2.0));
    assert!(held.waypoints().is_empty());
    assert_eq!(cursor.active_segment(), 1);
}
