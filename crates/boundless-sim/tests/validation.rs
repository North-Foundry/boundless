use std::time::Duration;

use boundless_core::{AxisSpace, LinearPath, MotionError, TimedMovement};
use boundless_sim::{Simulation, SimulationError};

/**
 * Verify that an empty plan records only the commanded initial state.
 */
#[test]
fn empty_sequence() {
    let space = AxisSpace::builder().linear("slide").build().unwrap();
    let trace = Simulation::builder()
        .axis_space(space)
        .initial_position([3.5])
        .build()
        .unwrap()
        .run()
        .unwrap();
    assert_eq!(trace.metadata().duration_ns(), 0);
    assert_eq!(trace.metadata().movement_count(), 0);
    assert_eq!(trace.samples().len(), 1);
    assert_eq!(trace.samples()[0].coordinates(), [3.5]);
}

/**
 * Check invalid configurations and failed appends without changing the plan.
 */
#[test]
fn invalid_simulation_and_movement() {
    let space = AxisSpace::builder().linear("slide").build().unwrap();
    assert!(matches!(
        Simulation::builder().build(),
        Err(SimulationError::MissingAxisSpace)
    ));
    assert!(matches!(
        Simulation::builder().cycle_time(Duration::ZERO).build(),
        Err(SimulationError::ZeroCycleTime)
    ));
    assert!(matches!(
        Simulation::builder()
            .axis_space(space.clone())
            .initial_position([0.0; 2])
            .build(),
        Err(SimulationError::Axis(_))
    ));
    let mut simulation = Simulation::builder()
        .axis_space(space.clone())
        .initial_position([0.0])
        .build()
        .unwrap();
    assert_eq!(
        simulation.move_linear([0.0], Duration::ZERO),
        Err(SimulationError::Motion(MotionError::ZeroDuration))
    );
    let duration = Duration::from_millis(1);
    let incompatible = AxisSpace::builder().rotary("slide").build().unwrap();
    let path = LinearPath::new(
        incompatible.position([0.0]).unwrap(),
        incompatible.position([1.0]).unwrap(),
    )
    .unwrap();
    assert_eq!(
        simulation.append(TimedMovement::new(path, duration).unwrap()),
        Err(SimulationError::IncompatibleAxisSpace)
    );
    let path = LinearPath::new(
        space.position([1.0]).unwrap(),
        space.position([2.0]).unwrap(),
    )
    .unwrap();
    assert_eq!(
        simulation.append(TimedMovement::new(path, duration).unwrap()),
        Err(SimulationError::DiscontinuousMovement)
    );
    assert_eq!(simulation.run().unwrap().metadata().movement_count(), 0);
}

/**
 * Reject a trace that would exceed configured bounds without allocating it.
 */
#[test]
fn resource_limit() {
    let space = AxisSpace::builder().linear("slide").build().unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(space)
        .initial_position([0.0])
        .cycle_time(Duration::from_nanos(1))
        .build()
        .unwrap();
    assert!(matches!(
        simulation.move_linear([1.0], Duration::from_millis(1_000)),
        Err(SimulationError::TraceLimit { .. })
    ));
    assert_eq!(simulation.run().unwrap().metadata().sample_count(), 1);
}

/**
 * Preserve the last representable time and reject a subsequent overflowing append.
 */
#[test]
fn checked_extreme_timestamps() {
    let limit = Duration::from_nanos(u64::MAX);
    let space = AxisSpace::builder().linear("slide").build().unwrap();
    assert!(matches!(
        Simulation::builder()
            .cycle_time(limit + Duration::from_nanos(1))
            .build(),
        Err(SimulationError::TimestampOverflow)
    ));
    let mut simulation = Simulation::builder()
        .axis_space(space)
        .initial_position([0.0])
        .cycle_time(limit)
        .build()
        .unwrap();
    simulation.move_linear([1.0], limit).unwrap();
    assert_eq!(
        simulation.move_linear([2.0], Duration::from_nanos(1)),
        Err(SimulationError::TimestampOverflow)
    );
    let trace = simulation.run().unwrap();
    assert_eq!(trace.metadata().duration_ns(), u64::MAX);
    assert_eq!(trace.samples().len(), 2);
    assert_eq!(trace.samples()[1].time_ns(), u64::MAX);
}
