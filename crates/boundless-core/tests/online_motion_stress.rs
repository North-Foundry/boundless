use std::time::Duration;

use boundless_core::{AxisKinematicLimit, OnlineMotion, OnlineMotionState};

// Fixed integer generator: failures can be reproduced by seed and tick index.
struct Random(u64);

impl Random {
    /**
     * Produce a reproducible 53-bit fraction in [0, 1).
     */
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1);
        (self.0 >> 11) as f64 / (1_u64 << 53) as f64
    }
}

/**
 * Check integral bounds for each derivative with scale-relative roundoff.
 * The context identifies the seed, configuration index and failing tick.
 */
fn checked_tick(
    motion: &mut OnlineMotion,
    target: f64,
    dt: Duration,
    v: f64,
    a: f64,
    j: f64,
    context: (u64, usize, usize),
) -> OnlineMotionState {
    let before = motion.state();
    let after = motion.tick(target, dt).unwrap_or_else(|error| {
        panic!("{error:?}: {motion:?}, target={target}, dt={dt:?}, limits={v}/{a}/{j}, context={context:?}")
    });
    let h = dt.as_secs_f64();
    let ev = 1e-12 * v;
    let ea = 1e-12 * a;
    // Endpoint bounds follow by integrating bounded acceleration and jerk,
    // even when a phase switch occurs inside the tick.
    assert!(after.position.is_finite());
    assert!(
        after.velocity.abs() <= v && after.acceleration.abs() <= a,
        "before={before:?}, after={after:?}, limits={v}/{a}/{j}, context={context:?}"
    );
    assert!(
        (after.acceleration - before.acceleration).abs() <= j * h + ea,
        "before={before:?}, after={after:?}, dt={dt:?}, context={context:?}"
    );
    assert!(
        (after.velocity - before.velocity).abs() <= a * h + ev,
        "before={before:?}, after={after:?}, dt={dt:?}, context={context:?}"
    );
    assert!(
        (after.velocity - before.velocity - h * before.acceleration).abs() <= j * h * h / 2.0 + ev,
        "before={before:?}, after={after:?}, dt={dt:?}, context={context:?}"
    );
    let predicted = before.position + h * before.velocity + 0.5 * h * h * before.acceleration;
    let rounding = 1e-12 * (before.position.abs() + after.position.abs() + h * v + h * h * a);
    assert!(
        (after.position - predicted).abs() <= j * h.powi(3) / 6.0 + rounding,
        "before={before:?}, after={after:?}, dt={dt:?}, context={context:?}"
    );
    after
}

/**
 * Vary both the limit ratios and the period from 1 ns to just below 100 ms.
 * The long run reproduces the original unrestricted random target stream.
 */
fn sequence(seed: u64, cases: usize, ticks: usize, inject_boundaries: bool) {
    let mut random = Random(seed);
    for case in 0..cases {
        let v = 10_f64.powf(random.unit() * 8.0 - 4.0);
        let a = v * 10_f64.powf(random.unit() * 5.0 - 1.0);
        let j = a * 10_f64.powf(random.unit() * 6.0 - 1.0);
        let limits = AxisKinematicLimit::new(Some(v), Some(a), None, Some(j)).unwrap();
        let mut motion = OnlineMotion::new(0.0, limits).unwrap();
        for tick in 0..ticks {
            let dt = Duration::from_nanos(10_f64.powf(random.unit() * 8.0) as u64);
            let random_target = (4.0 * random.unit() - 2.0) * v;
            let target = match tick % 8 {
                _ if !inject_boundaries => random_target,
                0 => v,
                1 => -v,
                2 => v.next_down(),
                3 => -v.next_up(),
                4 => v * 1e-12,
                5 => 0.0,
                _ => random_target,
            };
            checked_tick(&mut motion, target, dt, v, a, j, (seed, case, tick));
        }
        // A single held request has enough time to unwind, ramp, hold and
        // release from any reachable state. Bound the virtual time explicitly.
        let seconds = 1.0 + 4.0 * a / j + 2.0 * v / a + 4.0 * (v / j).sqrt();
        let target = -0.375 * v;
        let end = checked_tick(
            &mut motion,
            target,
            Duration::from_secs_f64(seconds),
            v,
            a,
            j,
            (seed, case, ticks),
        );
        assert_eq!(end.velocity, target, "seed={seed}, case={case}");
        assert_eq!(end.acceleration, 0.0, "seed={seed}, case={case}");
        let coast = checked_tick(
            &mut motion,
            target,
            Duration::from_millis(1),
            v,
            a,
            j,
            (seed, case, ticks + 1),
        );
        assert_eq!(coast.velocity, target);
        assert_eq!(coast.acceleration, 0.0);
    }
}

/**
 * Interleave random inputs with sign changes, tiny requests and saturation.
 */
#[test]
fn seeded_variable_period_rapid_retarget() {
    for seed in [2387, 0x5eed_cafe, 0x1234_5678] {
        sequence(seed, 12, 400, true);
    }
}

/**
 * Exercise the original million-tick validation with 200 configurations.
 */
#[test]
#[ignore = "one million deterministic ticks; run explicitly in release mode"]
fn million_tick_stress() {
    sequence(2387, 200, 5000, false);
}

/**
 * Cross the acceleration cap at 30,000 neighboring velocity limits.
 */
#[test]
fn triangular_boundary_sweep() {
    // At A²/J the triangular profile just touches the acceleration cap.
    // Probe the adjacent representable velocity limits on both sides.
    for i in 1..=100 {
        for k in 1..=100 {
            let a = i as f64 / 7.0;
            let j = k as f64 / 5.0;
            let threshold = a * a / j;
            for v in [threshold.next_down(), threshold, threshold.next_up()] {
                let limits = AxisKinematicLimit::new(Some(v), Some(a), None, Some(j)).unwrap();
                let mut motion = OnlineMotion::new(0.0, limits).unwrap();
                let duration = Duration::from_secs_f64(1.0 + 4.0 * a / j + 2.0 * v / a);
                let end = checked_tick(&mut motion, v, duration, v, a, j, (0, i, k));
                assert_eq!(end.velocity, v, "a={a}, j={j}");
                assert_eq!(end.acceleration, 0.0);
                let reverse = checked_tick(&mut motion, -v, duration, v, a, j, (0, i, k));
                assert_eq!(reverse.velocity, -v);
                assert_eq!(reverse.acceleration, 0.0);
            }
        }
    }
}

/**
 * Follow 500 mirrored out-and-back moves without resetting the tracker.
 * Individual displacements are smaller than one ulp of the starting position.
 */
#[test]
#[ignore = "one million consecutive 1 ms ticks at a large origin"]
fn sustained_round_trips() {
    let origin = 1e14;
    let limits = AxisKinematicLimit::new(Some(1.0), Some(4.0), None, Some(16.0)).unwrap();
    let mut motion = OnlineMotion::new(origin, limits).unwrap();
    for cycle in 0..500 {
        for (segment, target) in [0.5, 0.0, -0.5, 0.0].into_iter().enumerate() {
            for tick in 0..500 {
                checked_tick(
                    &mut motion,
                    target,
                    Duration::from_millis(1),
                    1.0,
                    4.0,
                    16.0,
                    (0, cycle, 500 * segment + tick),
                );
            }
            assert_eq!(motion.state().velocity, target);
            assert_eq!(motion.state().acceleration, 0.0);
            if segment == 1 {
                assert_eq!(motion.state().position, origin + 0.25);
            }
        }
        assert_eq!(motion.state().position, origin);
    }
}
