use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, ForwardBackwardLookAhead, TrapezoidalProfileGenerator,
};

type TestResult = Result<(), Box<dyn std::error::Error>>;

/**
 * Generate reproducible non-axis-aligned arms without global random state.
 * Keep lengths and turn sines away from degeneracy in this positive domain.
 */
fn direction(seed: &mut u64) -> [Scalar; 3] {
    std::array::from_fn(|_| {
        *seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        (*seed >> 11) as Scalar / (1_u64 << 52) as Scalar - 1.0
    })
}

/**
 * Compare constructed fillets with the independent chord/sagitta relation.
 * With half-chord c and sagitta g, R = (c²+g²)/(2g). The perpendicular
 * bisector meets the original vertex at distance D from the arc midpoint.
 */
fn verify_arc(geometry: &Geometry, corner: &[Scalar], radius: Scalar, bound: Scalar) -> TestResult {
    let curve = geometry.curve().unwrap();
    let (a, b) = geometry.endpoints();
    let mut mid = [0.0; 3];
    curve.sample(0.5, &mut mid)?;
    let norm = |delta: [Scalar; 3]| delta[0].hypot(delta[1]).hypot(delta[2]);
    let c = 0.5 * norm(std::array::from_fn(|i| a.as_slice()[i] - b.as_slice()[i]));
    let g = norm(std::array::from_fn(|i| {
        mid[i] - a.as_slice()[i].midpoint(b.as_slice()[i])
    }));
    let distance = norm(std::array::from_fn(|i| mid[i] - corner[i]));
    assert!(distance <= bound, "{distance} > {bound}");
    let scale = corner.iter().fold(radius, |s, v| s.max(v.abs()));
    // Sensitivity of (c²/g + g)/2 to chord and sagitta errors.
    let radius_error = 64.0 * Scalar::EPSILON * scale * (1.0 + c / g).powi(2);
    assert!(((c * c / g + g) * 0.5 - radius).abs() <= radius_error);
    let length = curve.length().value();
    let h = Scalar::EPSILON.cbrt();
    for u in [0.0, 0.25, 0.5, 0.75, 1.0] {
        let mut sample = [0.0; 3];
        let mut before = sample;
        let mut after = sample;
        curve.sample(u, &mut sample)?;
        curve.sample((u - h).max(0.0), &mut before)?;
        curve.sample((u + h).min(1.0), &mut after)?;
        if u == 0.0 {
            assert_eq!(sample, a.as_slice());
        }
        if u == 1.0 {
            assert_eq!(sample, b.as_slice());
        }
        let mut tangent = [0.0; 3];
        for i in 0..3 {
            let d = curve.derivatives(u, i)?;
            tangent[i] = d.first;
            let du = if u == 0.0 || u == 1.0 { h } else { 2.0 * h };
            let numerical = (after[i] - before[i]) / du;
            // Taylor remainder bounded by the maximum second derivative
            // times h/2, plus cancellation in the two represented samples.
            let error = curve.bounds(i)?.second * h * 0.5 + 16.0 * Scalar::EPSILON * scale / h;
            assert!((numerical - d.first).abs() <= error);
        }
        assert!((norm(tangent) - length).abs() <= 64.0 * Scalar::EPSILON * length);
    }
    Ok(())
}

/**
 * Scale space, tolerance, speed and both slopes together. The same turn
 * should retain its time law up to binary64 arithmetic and the ns grid.
 */
#[test]
fn seeded_oblique_turns_preserve_certificates_and_scaled_time() -> TestResult {
    let axes = AxisSpace::builder()
        .linear("a")
        .linear("b")
        .linear("c")
        .build()?;
    let mut seed = 0x75a3_9741_4be2_113b;
    for case in 0..128 {
        let incoming = direction(&mut seed);
        let outgoing = direction(&mut seed);
        let mut reference = None;
        for scale in [1.0 / 1024.0, 1.0, 1024.0] {
            let corner = [3.0 * scale, -4.0 * scale, 2.0 * scale];
            let start: [Scalar; 3] =
                std::array::from_fn(|i| corner[i] - 20.0 * scale * incoming[i]);
            let end: [Scalar; 3] = std::array::from_fn(|i| corner[i] + 12.0 * scale * outgoing[i]);
            let mut blocks = Vec::new();
            for pair in [start, corner, end].windows(2) {
                let path = LinearPath::new(axes.position(pair[0])?, axes.position(pair[1])?)?;
                blocks.push(
                    MotionBlock::new(path, FeedRate::millimeters_per_second(12.0 * scale)?)
                        .with_path_control(PathControl::Blend {
                            tolerance: PathTolerance::new(0.01 * scale)?,
                        }),
                );
            }
            let geo = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
            let again = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
            assert_eq!(geo.diagnostics(), again.diagnostics());
            let CornerDiagnostic::Blended {
                radius: Some(r),
                deviation_bound,
            } = geo.diagnostics()[0]
            else {
                panic!("case {case} {:?}", geo.diagnostics())
            };
            assert!(deviation_bound <= 0.01 * scale);
            verify_arc(geo.segments()[1].geometry(), &corner, r, deviation_bound)?;
            let limit = AxisKinematicLimit::default()
                .with_velocity(15.0 * scale)?
                .with_acceleration(60.0 * scale)?
                .with_deceleration(40.0 * scale)?;
            let limits = AxisKinematicLimits::new(axes.clone(), [limit; 3])?;
            let plan = MotionPlanner::new().plan_geometry(
                &geo,
                &limits,
                &TrapezoidalProfileGenerator,
                &ForwardBackwardLookAhead,
            )?;
            assert!(
                plan.boundary_velocities()[1..3]
                    .iter()
                    .all(|v| *v > 0.0 && *v <= 12.0 * scale),
                "case {case}: {:?}",
                plan.boundary_velocities()
            );
            assert!(plan.end_times().windows(2).all(|p| p[0] < p[1]));
            let time = plan.duration().as_nanos();
            assert!(time > 0);
            let original = *reference.get_or_insert(time);
            assert!(time.abs_diff(original) <= 3, "{case} {time} {original}");
        }
    }
    Ok(())
}
