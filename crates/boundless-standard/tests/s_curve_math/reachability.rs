use super::*;

/**
 * Show the raw direct-transition distance is nonmonotone, while the public
 * look-ahead envelope remains monotone and preserves a feasible known speed.
 */
#[test]
fn look_ahead_envelope_is_monotone_across_a_near_equal_dip() {
    use boundless_sdk::MotionLaw;
    use boundless_standard::SCurveMotionLaw;
    let law = SCurveMotionLaw;
    let limits = constraints(1.0, 3.0, 0.5, 1.0, 1.0);
    let cap = law.propagation_limit(&limits).unwrap();
    let mut previous = [0.0; 2];
    for step in 0..=2000 {
        let known = cap * step as Scalar / 2000.0;
        let forward = law.reachable_exit(&limits, known).unwrap();
        let backward = law.reachable_entry(&limits, known).unwrap();
        assert!(forward <= backward);
        for (index, bound) in [forward, backward].into_iter().enumerate() {
            assert!(bound >= previous[index] && (known..=cap).contains(&bound));
            previous[index] = bound;
            let (entry, exit) = if index == 0 {
                (known, bound)
            } else {
                (bound, known)
            };
            law.generate_between(&limits, entry, exit).unwrap();
        }
    }
}

/**
 * Directly generate the independently identified pair that needs a dip: its
 * direct transition exceeds unit distance but a lower plateau fits.
 */
#[test]
fn near_equal_boundary_pair_is_certified_by_actual_generation() {
    use boundless_sdk::MotionLaw;
    use boundless_standard::SCurveMotionLaw;
    let law = SCurveMotionLaw;
    let limits = ProgressConstraints::new(Some(1.0), Some(1.0), Some(1.0), Some(1.0)).unwrap();
    let entry = 0.975;
    let exit = 0.1;
    let direct_gap: Scalar = exit - entry;
    let ramp = (direct_gap.abs() / limits.max_jerk().unwrap()).sqrt();
    assert!((entry + exit) * ramp > 1.0);
    let profile = law.generate_between(&limits, entry, exit).unwrap();
    check_profile(
        &SCurveProfile::with_boundaries(&limits, entry, exit).unwrap(),
        &limits,
        entry,
        exit,
    );
    assert!(!profile.duration().is_zero());
}
