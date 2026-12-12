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

/**
 * Saturated ramps with exactly integral theoretical times expose rounding
 * differences between reachability and profile construction.
 */
#[test]
fn saturated_grid_pairs_are_executable() -> Result<(), Box<dyn std::error::Error>> {
    let law = TrapezoidalProfileGenerator;
    for ticks in [
        10_000_u64,
        100_000,
        1_000_000,
        10_000_000,
        100_000_000,
        500_000_000,
    ] {
        let seconds = std::time::Duration::from_nanos(ticks).as_secs_f64();
        for index in 1..1000 {
            let fraction = Scalar::from(index) / 1000.0;
            let known = fraction / seconds;
            let slope = 2.0 * (1.0 - fraction) / (seconds * seconds);
            let constraints =
                ProgressConstraints::new(Some(4.0 / seconds), Some(slope), Some(slope), None)?;
            let bound = law.reachable_exit(&constraints, known)?;
            law.generate_between(&constraints, known, bound)?;
            law.generate_between(&constraints, bound, known)?;
        }
    }
    Ok(())
}

/**
 * A few nanoseconds can dominate the ideal ramp duration. The conservative
 * speed envelope must remain monotone and keep shared boundaries executable.
 */
#[test]
fn nanosecond_junctions_keep_moving() -> Result<(), Box<dyn std::error::Error>> {
    let law = TrapezoidalProfileGenerator;
    let constraints = ProgressConstraints::new(Some(2e9), Some(1e18), Some(1e18), None)?;
    let domain = law.propagation_limit(&constraints)?;
    let mut previous = 0.0;
    for index in 0..=200 {
        let next = law.reachable_exit(&constraints, domain * Scalar::from(index) / 200.0)?;
        assert!(next >= previous);
        previous = next;
    }
    let outside = ProgressConstraints::new(Some(2e8), Some(1e16), Some(1e16), None)?;
    assert!(matches!(
        law.reachable_exit(&outside, 2e8),
        Err(ProfileError::UnsupportedConstraint { .. })
    ));
    assert_eq!(
        law.generate_between(&outside, 2e8, 2e8)?
            .duration()
            .as_nanos(),
        5
    );
    let axes = AxisSpace::builder().linear("slide").build()?;
    let limits = AxisKinematicLimits::new(
        axes.clone(),
        [AxisKinematicLimit::default()
            .with_acceleration(1e17)?
            .with_deceleration(1e17)?],
    )?;
    let mut blocks = Vec::new();
    for (from, to) in [(0.0, 3.0), (3.0, 4.0), (4.0, 7.0)] {
        blocks.push(MotionBlock::new(
            LinearPath::new(axes.position([from])?, axes.position([to])?)?,
            FeedRate::millimeters_per_second(6e8)?,
        ));
    }
    let plan =
        MotionPlanner::new().plan_sequence(&blocks, &limits, &law, &ForwardBackwardLookAhead)?;
    assert!(
        plan.boundary_velocities()[1..3]
            .iter()
            .all(|speed| *speed > 0.0)
    );
    let end = 1.0_f64.next_up();
    let fast = ProgressConstraints::new(Some(end), Some(Scalar::MAX), Some(Scalar::MAX), None)?;
    let profile = law.generate_between(&fast, 1.0, end)?;
    assert_eq!(profile.sample(profile.duration())?.velocity(), Some(end));
    Ok(())
}
