//! Validate planner coordinates before spawning a producer.

use super::*;

/**
 * Reject mismatched compiled dimensions and origins before starting the planner.
 */
#[test]
fn incompatible_planner_dimensions() {
    let axes = Arc::new(vec!["X".into(), "Z".into()]);
    let program = Prepared::compile(axes, "G01 Z1 F600".into()).unwrap();
    let limits = Limits {
        velocity: 100.,
        acceleration: 1000.,
        jerk: 10000.,
        cycle: Duration::from_millis(1),
    };
    for (slots, initial) in [
        (&[0][..], vec![0.]),
        (&[0, 2][..], vec![0.]),
        (&[0, 2][..], vec![0., 0., 0.]),
        (&[0, 1, 2][..], vec![0., 0., 0.]),
    ] {
        let ownership = AxisOwnership::new(3, slots).unwrap();
        assert!(matches!(
            Producer::start(&program, initial, limits, ownership),
            Err(Error::Configuration)
        ));
    }
}
