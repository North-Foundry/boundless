use std::time::Duration;

use boundless_core::{AxisSpace, FeedRate};
use boundless_sim::Simulation;

/**
 * Verify the default grid and exact endpoints for the two-second reference case.
 */
#[test]
fn reference_trace_is_repeatable() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(space)
        .initial_position([0.0; 3])
        .build()
        .unwrap();
    simulation
        .move_linear([10.0, 20.0, 30.0], Duration::from_secs(2))
        .unwrap();
    let trace = simulation.run().unwrap();
    assert_eq!(trace, simulation.run().unwrap());
    assert_eq!(trace.metadata().sample_count(), 2001);
    assert_eq!(trace.metadata().duration_ns(), 2_000_000_000);
    assert_eq!(trace.samples()[0].time_ns(), 0);
    assert_eq!(trace.samples()[0].movement_index(), None);
    assert_eq!(trace.samples()[0].coordinates(), [0.0; 3]);
    assert_eq!(trace.samples()[1000].coordinates(), [5.0, 10.0, 15.0]);
    let last = trace.samples().last().unwrap();
    assert_eq!(last.index(), 2000);
    assert_eq!(last.time_ns(), 2_000_000_000);
    assert_eq!(last.coordinates(), [10.0, 20.0, 30.0]);
}

/**
 * Check global-grid sampling around several off-grid and coincident boundaries.
 */
#[test]
fn multiple_boundaries_between_cycles() {
    let space = AxisSpace::builder()
        .linear("slide")
        .linear("fixed")
        .build()
        .unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(space)
        .initial_position([0.0, 9.0])
        .cycle_time(Duration::from_nanos(10))
        .build()
        .unwrap();
    for (duration, target) in [(2, 1.0), (3, -2.0), (10, 8.0), (5, 8.0), (3, 5.0)] {
        simulation
            .move_linear([target, 9.0], Duration::from_nanos(duration))
            .unwrap();
    }
    let trace = simulation.run().unwrap();
    let logical_samples: Vec<_> = trace
        .samples()
        .iter()
        .map(|sample| {
            assert_eq!(sample.coordinates()[1], 9.0);
            (
                sample.time_ns(),
                sample.movement_index(),
                sample.coordinates()[0],
            )
        })
        .collect();
    assert_eq!(
        logical_samples,
        [
            (0, None, 0.0),
            (2, Some(0), 1.0),
            (5, Some(1), -2.0),
            (10, Some(2), 3.0),
            (15, Some(2), 8.0),
            (20, Some(3), 8.0),
            (23, Some(4), 5.0),
        ]
    );
    assert!(
        trace
            .samples()
            .windows(2)
            .all(|pair| pair[0].time_ns() < pair[1].time_ns())
    );
}

/**
 * Execute multiple feeds and an explicit duration on the same global grid.
 */
#[test]
fn mixes_programming_modes_with_exact_boundaries() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(axes)
        .initial_position([0.0, 0.0])
        .build()
        .unwrap();
    simulation
        .move_linear(
            [10.0, 0.0],
            FeedRate::millimeters_per_minute(600.0).unwrap(),
        )
        .unwrap();
    simulation
        .move_linear(
            [10.0, 20.0],
            FeedRate::millimeters_per_minute(1200.0).unwrap(),
        )
        .unwrap();
    simulation
        .move_linear([0.0, 20.0], Duration::from_secs(2))
        .unwrap();

    let trace = simulation.run().unwrap();
    assert_eq!(trace, simulation.run().unwrap());
    assert_eq!(trace.metadata().movement_count(), 3);
    assert_eq!(trace.metadata().duration_ns(), 4_000_000_000);
    assert_eq!(trace.samples().len(), 4_001);
    for (index, time, target) in [
        (1_000, 1_000_000_000, [10.0, 0.0]),
        (2_000, 2_000_000_000, [10.0, 20.0]),
        (4_000, 4_000_000_000, [0.0, 20.0]),
    ] {
        assert_eq!(trace.samples()[index].time_ns(), time);
        assert_eq!(trace.samples()[index].coordinates(), target);
    }
}

/**
 * Plan a linear movement from feed and preserve the ordinary sampling grid.
 */
#[test]
fn feed_programmed_move_uses_planned_duration() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let run_at_cycle = |cycle_time| {
        let mut simulation = Simulation::builder()
            .axis_space(space.clone())
            .initial_position([0.0, 0.0])
            .cycle_time(cycle_time)
            .build()
            .unwrap();
        simulation
            .move_linear(
                [12.0, 16.0],
                FeedRate::millimeters_per_second(10.0).unwrap(),
            )
            .unwrap();
        simulation.run().unwrap()
    };
    let trace = run_at_cycle(Duration::from_millis(500));
    let faster_grid = run_at_cycle(Duration::from_millis(250));
    assert_ne!(
        trace.samples()[1].time_ns(),
        faster_grid.samples()[1].time_ns()
    );
    assert_eq!(
        trace.samples()[1].commanded_velocity(),
        faster_grid.samples()[1].commanded_velocity()
    );
    assert_eq!(trace.metadata().duration_ns(), 2_000_000_000);
    assert_eq!(trace.metadata().sample_count(), 5);
    assert!(trace.samples()[0].commanded_velocity().is_none());
    assert_eq!(
        trace.samples()[1]
            .commanded_velocity()
            .unwrap()
            .axis_velocities(),
        [Some(6.0), Some(8.0)]
    );
    assert!(std::ptr::eq(
        trace.samples()[1].commanded_velocity().unwrap(),
        trace.samples()[2].commanded_velocity().unwrap(),
    ));
    assert_eq!(
        trace.samples()[2]
            .commanded_velocity()
            .unwrap()
            .path_velocity()
            .unwrap()
            .value(),
        10.0
    );
    assert!(
        trace
            .samples()
            .last()
            .unwrap()
            .commanded_velocity()
            .is_none()
    );
    assert_eq!(trace.samples()[2].coordinates(), [6.0, 8.0]);
    assert_eq!(trace.samples().last().unwrap().coordinates(), [12.0, 16.0]);
}
