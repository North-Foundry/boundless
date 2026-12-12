use boundless_sdk::prelude::*;
use boundless_standard::{ForwardBackwardLookAhead, TrapezoidalProfileGenerator};

/**
 * Stress asymmetric acceleration and braking with equal short blocks over a
 * wide range of physical scales. Verify both reachable envelopes analytically.
 */
#[test]
fn short_asymmetric_chains() {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    let mut failures = 0;
    for length in [1.0e-5, 0.001, 0.01, 0.1, 1.0, 10.0, 100.0] {
        let blocks: Vec<_> = (0..32)
            .map(|i| {
                let pos = |n: i32| axes.position([length * Scalar::from(n)]).unwrap();
                MotionBlock::new(
                    LinearPath::new(pos(i), pos(i + 1)).unwrap(),
                    FeedRate::millimeters_per_second(100.0).unwrap(),
                )
            })
            .collect();
        for acceleration in [1.0, 17.0, 200.0, 999.0, 10000.0] {
            for deceleration in [1.0, 50.0, 300.0, 1000.0, 10000.0] {
                let limits = AxisKinematicLimits::new(
                    axes.clone(),
                    [AxisKinematicLimit::default()
                        .with_acceleration(acceleration)
                        .unwrap()
                        .with_deceleration(deceleration)
                        .unwrap()],
                )
                .unwrap();
                match MotionPlanner::new().plan_sequence(
                    &blocks,
                    &limits,
                    &TrapezoidalProfileGenerator,
                    &ForwardBackwardLookAhead,
                ) {
                    Ok(plan) => {
                        for window in plan.boundary_velocities().windows(2) {
                            let change =
                                (window[1] - window[0]) * (window[1] + window[0]) / (2.0 * length);
                            assert!(
                                change <= acceleration * (1.0 + 1e-10)
                                    && -change <= deceleration * (1.0 + 1e-10)
                            );
                        }
                    }
                    Err(error) => {
                        eprintln!("{length}, {acceleration}, {deceleration} failed: {error}");
                        failures += 1;
                    }
                }
            }
        }
    }
    assert_eq!(failures, 0);
}
