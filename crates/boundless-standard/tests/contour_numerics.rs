use boundless_sdk::prelude::*;
use boundless_standard::CircularBlendingStrategy;

type TestResult = Result<(), Box<dyn std::error::Error>>;

/**
 * Build a Cartesian fixture without assuming conventional axis names.
 */
fn axes(dimension: usize) -> AxisSpace {
    let builder = (0..dimension).fold(AxisSpace::builder(), |builder, index| {
        builder.linear(format!("axis-{index}"))
    });
    builder.build().unwrap()
}

/**
 * Evaluate a turn of the specified scale and angle with stationary extra axes.
 */
fn corner_plan(
    axes: &AxisSpace,
    scale: Scalar,
    angle: Scalar,
    tolerance: Scalar,
) -> Result<GeometricPlan, Box<dyn std::error::Error>> {
    let mut origin = vec![0.0; axes.dimension()];
    let mut corner = vec![0.0; axes.dimension()];
    let mut end = vec![0.0; axes.dimension()];
    origin[0] = -scale;
    corner[0] = 0.0;
    end[0] = scale * angle.cos();
    end[1] = scale * angle.sin();
    let start = axes.position(origin)?;
    let corner = axes.position(corner)?;
    let end = axes.position(end)?;
    let feed = FeedRate::millimeters_per_second(10.0)?;
    let control = PathControl::Blend {
        tolerance: PathTolerance::new(tolerance)?,
    };
    let blocks = [
        MotionBlock::new(LinearPath::new(start, corner.clone())?, feed).with_path_control(control),
        MotionBlock::new(LinearPath::new(corner, end)?, feed).with_path_control(control),
    ];
    Ok(PathPlanner::plan(&blocks, &CircularBlendingStrategy)?)
}

/**
 * Exercise the plane construction and analytical deviation certificate in
 * four dimensions across acute, right, obtuse and near-reversal turns.
 */
#[test]
fn deterministic_angle_sweep_and_higher_dimensional_certificate() -> TestResult {
    let axes = axes(4);
    let tolerance = 0.2;
    for angle in [
        0.01,
        0.1,
        0.4,
        0.9,
        std::f64::consts::FRAC_PI_2,
        2.4,
        3.0,
        std::f64::consts::PI - 1e-4,
    ] {
        let first = corner_plan(&axes, 10.0, angle, tolerance)?;
        let second = corner_plan(&axes, 10.0, angle, tolerance)?;
        assert_eq!(first.diagnostics(), second.diagnostics());
        let CornerDiagnostic::Blended {
            radius: Some(radius),
            deviation_bound,
        } = first.diagnostics()[0]
        else {
            panic!(
                "expected a certified fillet at angle {angle}: {:?}",
                first.diagnostics()
            );
        };
        let exact_local_hausdorff =
            radius * 2.0 * (angle * 0.25).sin().powi(2) / (angle * 0.5).cos();
        assert!(deviation_bound >= exact_local_hausdorff);
        assert!(deviation_bound <= tolerance);
        assert_eq!(first.segments().len(), 3);
        assert_eq!(
            first.segments()[0].geometry().endpoints().1,
            first.segments()[1].geometry().endpoints().0
        );
        assert_eq!(
            first.segments()[1].geometry().endpoints().1,
            first.segments()[2].geometry().endpoints().0
        );
        let curve = first.segments()[1].geometry().curve().unwrap();
        let repeated_curve = second.segments()[1].geometry().curve().unwrap();
        let length = curve.length().value();
        for axis in 0..axes.dimension() {
            let entry = curve.derivatives(0.0, axis)?.first / length;
            let exit = curve.derivatives(1.0, axis)?.first / length;
            let expected_entry = if axis == 0 { 1.0 } else { 0.0 };
            let expected_exit = match axis {
                0 => angle.cos(),
                1 => angle.sin(),
                _ => 0.0,
            };
            assert!((entry - expected_entry).abs() < 1e-12);
            assert!((exit - expected_exit).abs() < 1e-12);
        }
        for sample in 0..=100 {
            let mut point = vec![0.0; axes.dimension()];
            let mut repeated_point = vec![0.0; axes.dimension()];
            curve.sample(sample as Scalar / 100.0, &mut point)?;
            repeated_curve.sample(sample as Scalar / 100.0, &mut repeated_point)?;
            assert!(point.iter().all(|coordinate| coordinate.is_finite()));
            assert_eq!(point, repeated_point);
        }
    }
    Ok(())
}

/**
 * Large translated coordinates consume part of the geometric error budget;
 * the reported bound must still fit the user's tolerance or planning falls
 * back to the exact corner.
 */
#[test]
fn large_coordinates_budget_roundoff_conservatively() -> TestResult {
    let axes = axes(3);
    let offset = 1.0e9;
    let make = |coordinates: [Scalar; 3]| axes.position(coordinates);
    let start = make([offset - 1000.0, offset, offset])?;
    let corner = make([offset, offset, offset])?;
    let end = make([offset, offset + 1000.0, offset])?;
    let feed = FeedRate::millimeters_per_second(1.0)?;
    let blend = PathControl::Blend {
        tolerance: PathTolerance::new(0.1)?,
    };
    let blocks = [
        MotionBlock::new(LinearPath::new(start, corner.clone())?, feed).with_path_control(blend),
        MotionBlock::new(LinearPath::new(corner, end)?, feed).with_path_control(blend),
    ];
    let result = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    if let CornerDiagnostic::Blended {
        deviation_bound, ..
    } = result.diagnostics()[0]
    {
        assert!(deviation_bound <= 0.1);
    } else {
        assert_eq!(
            result.diagnostics()[0],
            CornerDiagnostic::Fallback(BlendFallback::InsufficientPrecision)
        );
        assert_eq!(
            result.segments()[0].geometry().endpoints().1,
            result.segments()[1].geometry().endpoints().0
        );
    }
    Ok(())
}

/**
 * Reject invalid tolerance values and verify mixed linear/rotary coordinates
 * are never silently interpreted as one Euclidean distance.
 */
#[test]
fn invalid_tolerances_and_mixed_units_are_rejected_or_fallback() -> TestResult {
    for invalid in [
        0.0,
        -1.0,
        Scalar::NAN,
        Scalar::INFINITY,
        Scalar::NEG_INFINITY,
    ] {
        assert!(
            matches!(PathTolerance::new(invalid), Err(PlanningError::InvalidTolerance(value)) if value == invalid || value.is_nan())
        );
    }
    let axes = AxisSpace::builder().linear("x").rotary("a").build()?;
    let start = axes.position([0.0, 0.0])?;
    let corner = axes.position([10.0, 0.0])?;
    let end = axes.position([10.0, 90.0])?;
    let feed = FeedRate::millimeters_per_second(1.0)?;
    let blend = PathControl::Blend {
        tolerance: PathTolerance::new(0.1)?,
    };
    let blocks = [
        MotionBlock::new(LinearPath::new(start, corner.clone())?, feed).with_path_control(blend),
        MotionBlock::new(LinearPath::new(corner, end)?, feed).with_path_control(blend),
    ];
    let result = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    assert_eq!(
        result.diagnostics()[0],
        CornerDiagnostic::Fallback(BlendFallback::UnsupportedGeometry)
    );
    assert_eq!(result.segments().len(), 2);
    Ok(())
}
