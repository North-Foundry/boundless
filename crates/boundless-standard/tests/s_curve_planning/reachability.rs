use super::support::*;
use boundless_sdk::prelude::*;
use boundless_standard::SCurveMotionLaw;

/**
 * Check jerk-limited forward and backward reachability against a closed-form
 * triangular-transition reference independent of the motion-law code.
 */
#[test]
fn reachability_matches_triangular_jerk_reference() -> TestResult {
    let law = SCurveMotionLaw;
    let constraints = ProgressConstraints::new(Some(10.0), Some(8.0), Some(8.0), Some(8.0))?;
    let acceleration = constraints.max_acceleration().unwrap();
    let jerk = constraints.max_jerk().unwrap();
    // The reachability envelope maximizes distance over every slower speed.
    // In the triangular branch its worst transition gap is 2v/3, giving
    // distance = (4/3)*sqrt(2/3)*v^(3/2)/sqrt(J). Solving for unit distance
    // gives v = cbrt(27J/32). Its peak acceleration sqrt(2Jv/3) is below A.
    // This closed form is independent of the production envelope search.
    let expected = (27.0 * jerk / 32.0)
        .cbrt()
        .min(constraints.max_velocity().unwrap());
    assert!((2.0 * jerk * expected / 3.0).sqrt() < acceleration);
    let forward = law.reachable_exit(&constraints, 0.0)?;
    let backward = law.reachable_entry(&constraints, 0.0)?;
    // The public bound deliberately includes a nanosecond-fit reserve.
    assert!(
        forward > 0.0 && forward <= expected * (1.0 + 16.0 * Scalar::EPSILON),
        "forward={forward} expected={expected}"
    );
    assert!(backward > 0.0 && backward <= expected * (1.0 + 16.0 * Scalar::EPSILON));
    for v in [forward, backward] {
        let q = 2.0e-9;
        let reserve = (32.0 * q * v / jerk)
            .cbrt()
            .max((8.0 * q * v / acceleration).sqrt())
            .max(2.0 * q);
        let distance = (4.0 * v / 3.0) * (2.0 * v / (3.0 * jerk)).sqrt();
        assert!((distance + v * reserve - 1.0).abs() <= 16.0 * Scalar::EPSILON);
    }
    assert!(law.reachable_exit(&constraints, forward)? >= forward);
    assert!(law.reachable_entry(&constraints, backward)? >= backward);

    let profile = law.generate_between(&constraints, 0.0, forward)?;
    assert!(profile.duration() > std::time::Duration::ZERO);
    let end = profile.sample(profile.duration())?;
    assert_eq!(end.progress(), 1.0);
    assert_eq!(end.velocity(), Some(forward));
    assert_eq!(end.acceleration(), Some(0.0));
    Ok(())
}

/**
 * Use a fixed seed to exercise arbitrary axis counts, signed displacements,
 * stationary coordinates, and independently varied physical limits.
 */
#[test]
fn seeded_signed_and_stationary_axes_remain_synchronized() -> TestResult {
    let mut state = 0x5eed_cafe_d00d_f00d_u64;
    for case in 0..48 {
        state = next(state);
        let dimension = 1 + (state as usize % 8);
        let names = (0..dimension).map(|i| format!("A{i}")).collect::<Vec<_>>();
        let axes = make_axes(&names)?;
        let mut endpoint = Vec::with_capacity(dimension);
        let mut axis_limits = Vec::with_capacity(dimension);
        for axis in 0..dimension {
            state = next(state);
            let stationary = (axis + case) % 4 == 0;
            let magnitude = 2.0 + (state % 97) as Scalar;
            let sign = if state & 1 == 0 { 1.0 } else { -1.0 };
            endpoint.push(if stationary { 0.0 } else { sign * magnitude });
            axis_limits.push((
                40.0 + (state % 31) as Scalar,
                80.0 + (state % 53) as Scalar,
                70.0 + (state % 47) as Scalar,
                500.0 + (state % 211) as Scalar,
            ));
        }
        let limits = limits(&axes, &names, &axis_limits)?;
        let blocks = blocks(&axes, &[vec![0.0; dimension], endpoint.clone()], &[500.0])?;
        let planned = plan(&blocks, &limits)?;
        let movement = &planned.movements()[0];
        assert_eq!(
            movement
                .sample_at(movement.duration())?
                .position()
                .as_slice(),
            endpoint
        );
        for sample_index in 0..=128 {
            let at = movement.duration() * sample_index / 128;
            let progress = movement.progress_at(at)?;
            let velocity = movement.commanded_velocity_at(at)?.unwrap();
            let acceleration = movement.axis_acceleration_at(at)?.unwrap();
            let jerk = movement.axis_jerk_at(at)?.unwrap();
            let position = movement.sample_at(at)?.position().clone();
            for axis in 0..dimension {
                let expected_position = endpoint[axis] * progress;
                assert!(
                    (position.as_slice()[axis] - expected_position).abs()
                        <= roundoff(expected_position.abs().max(1.0)),
                    "seed case {case}, axis {axis} position"
                );
                if endpoint[axis] == 0.0 {
                    assert_eq!(velocity.axis_velocities()[axis], Some(0.0));
                    assert_eq!(acceleration[axis], 0.0);
                    assert_eq!(jerk[axis], 0.0);
                } else {
                    let (v, a, d, j) = axis_limits[axis];
                    assert!(velocity.axis_velocities()[axis].unwrap().abs() <= v + roundoff(v));
                    assert!(jerk[axis].abs() <= j + roundoff(j));
                    let normalized = movement
                        .profile_sample_at(at)?
                        .acceleration()
                        .expect("independent affine acceleration");
                    let along_travel = acceleration[axis] * endpoint[axis].signum();
                    if normalized >= 0.0 {
                        assert!(along_travel <= a + roundoff(a));
                    } else {
                        assert!(along_travel >= -d - roundoff(d));
                    }
                }
            }
        }
    }
    Ok(())
}

/**
 * Stress forward and backward propagation across a long connected batch,
 * including selected mandatory stops and nonzero intervening junctions.
 */
#[test]
fn thousand_block_lookahead_propagates_without_collapsing_to_stops() -> TestResult {
    let names = vec!["X".to_owned()];
    let axes = make_axes(&names)?;
    let limits = limits(&axes, &names, &[(120.0, 180.0, 160.0, 900.0)])?;
    let count = 1_000;
    let points = (0..=count)
        .map(|index| vec![index as Scalar * 2.0])
        .collect::<Vec<_>>();
    let mut blocks = blocks(&axes, &points, &vec![100.0; count])?;
    for index in [127, 511, 887] {
        blocks[index] = blocks[index].clone().stop_after();
    }
    let planned = plan(&blocks, &limits)?;
    assert_eq!(planned.movements().len(), count);
    assert_eq!(planned.boundary_velocities().len(), count + 1);
    assert_eq!(planned.boundary_velocities()[0], 0.0);
    assert_eq!(*planned.boundary_velocities().last().unwrap(), 0.0);
    for boundary in [128, 512, 888] {
        assert_eq!(planned.boundary_velocities()[boundary], 0.0);
    }
    assert!(planned.boundary_velocities()[1] > 0.0);
    assert!(planned.boundary_velocities()[500] > 0.0);
    assert!(planned.boundary_velocities()[700] > 0.0);
    assert!(planned.end_times().windows(2).all(|pair| pair[0] < pair[1]));
    Ok(())
}

/**
 * Advance the fixed-seed linear congruential sequence used by stress cases.
 */
fn next(state: u64) -> u64 {
    state
        .wrapping_mul(6_364_136_223_846_793_005)
        .wrapping_add(1)
}
