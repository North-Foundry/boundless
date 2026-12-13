use super::support::*;
use boundless_sdk::prelude::*;
use boundless_standard::{ForwardBackwardLookAhead, SCurveMotionLaw};

/**
 * Preserve explicit moving endpoint velocities and accept the supported
 * zero-acceleration boundary state on an open fragment.
 */
#[test]
fn open_fragment_preserves_nonzero_velocities_and_zero_accelerations() -> TestResult {
    let names = vec!["X".to_owned()];
    let axes = make_axes(&names)?;
    let limits = limits(&axes, &names, &[(100.0, 200.0, 200.0, 1_000.0)])?;
    let blocks = blocks(&axes, &[vec![0.0], vec![100.0]], &[60.0])?;
    let initial = MotionBoundary {
        velocity: 20.0,
        acceleration: Some(0.0),
    };
    let terminal = MotionBoundary {
        velocity: 15.0,
        acceleration: Some(0.0),
    };
    let fragment = MotionPlanner::new().plan_sequence_with_boundaries(
        &blocks,
        &limits,
        &SCurveMotionLaw,
        &ForwardBackwardLookAhead,
        initial,
        terminal,
    )?;
    assert_eq!(fragment.boundaries(), (initial, terminal));
    assert_eq!(fragment.boundary_velocities(), &[20.0, 15.0]);
    assert!(matches!(
        fragment.into_closed(),
        Err(PlanningError::OpenBoundary {
            endpoint: "initial"
        })
    ));
    Ok(())
}

/**
 * Reject explicitly requested nonzero boundary acceleration without
 * modifying the caller's requested state.
 */
#[test]
fn nonzero_boundary_acceleration_is_rejected_explicitly() -> TestResult {
    let names = vec!["X".to_owned()];
    let axes = make_axes(&names)?;
    let limits = limits(&axes, &names, &[(100.0, 200.0, 200.0, 1_000.0)])?;
    let blocks = blocks(&axes, &[vec![0.0], vec![100.0]], &[60.0])?;
    let initial = MotionBoundary {
        velocity: 20.0,
        acceleration: Some(3.0),
    };
    let result = MotionPlanner::new().plan_sequence_with_boundaries(
        &blocks,
        &limits,
        &SCurveMotionLaw,
        &ForwardBackwardLookAhead,
        initial,
        MotionBoundary::velocity(0.0),
    );
    assert!(matches!(
        result,
        Err(PlanningError::UnsupportedBoundaryAcceleration {
            endpoint: "initial",
            value: 3.0
        })
    ));
    Ok(())
}
