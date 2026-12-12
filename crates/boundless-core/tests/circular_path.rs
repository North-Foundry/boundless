use std::f64::consts::PI;

use boundless_core::{ArcLengthPath, AxisSpace, CircularPath, Path, PlanningError};

/**
 * Build an all-linear millimeter axis space with the requested dimension.
 */
fn linear_space(dimension: usize) -> AxisSpace {
    let mut builder = AxisSpace::builder();
    for axis in 0..dimension {
        builder = builder.linear(format!("A{axis}"));
    }
    builder.build().expect("valid linear axis space")
}

/**
 * Construct a planar fillet from incoming and outgoing unit directions.
 */
fn fillet_for_angle(angle: f64, tolerance: f64, max_trim: f64) -> CircularPath {
    let space = linear_space(2);
    let incoming = [1.0, 0.0];
    let outgoing = [angle.cos(), angle.sin()];
    let start = space
        .position(vec![-10.0 * incoming[0], -10.0 * incoming[1]])
        .unwrap();
    let corner = space.position(vec![0.0, 0.0]).unwrap();
    let end = space
        .position(vec![10.0 * outgoing[0], 10.0 * outgoing[1]])
        .unwrap();
    CircularPath::fillet(&start, &corner, &end, tolerance, max_trim).unwrap()
}

/**
 * Verify representative turning angles, the analytical tolerance guarantee,
 * trim capping, exact endpoints, and direct arc-length discovery.
 */
#[test]
fn fillet_supports_representative_turn_angles_and_caps() {
    for angle in [PI / 6.0, PI / 3.0, PI / 2.0, 2.0 * PI / 3.0, 5.0 * PI / 6.0] {
        let fillet = fillet_for_angle(angle, 0.8, 100.0);
        assert!(fillet.trim() <= 100.0);
        assert!(fillet.deviation_bound() <= 0.8);
        let analytical_deviation = fillet.radius() * (1.0 / (angle * 0.5).cos() - 1.0);
        assert!(fillet.deviation_bound() >= analytical_deviation);
        assert!((fillet.length().value() - fillet.radius() * angle).abs() < 1e-12);
        assert!(fillet.arc_length_path().is_some());
        let mut sample = [0.0; 2];
        fillet.sample(0.0, &mut sample).unwrap();
        assert_eq!(sample, fillet.start().as_slice());
        fillet.sample(1.0, &mut sample).unwrap();
        assert_eq!(sample, fillet.target().as_slice());
    }

    let short_arm = {
        let space = linear_space(2);
        let start = space.position(vec![-1.0, 0.0]).unwrap();
        let corner = space.position(vec![0.0, 0.0]).unwrap();
        let end = space.position(vec![0.0, 5.0]).unwrap();
        CircularPath::fillet(&start, &corner, &end, 100.0, 100.0).unwrap()
    };
    assert!(short_arm.trim() <= 1.0);
    assert!((short_arm.trim() - 1.0).abs() < 1e-12);
}

/**
 * Verify circular samples and differential geometry in a plane embedded in
 * three dimensions, including stationary coordinate bounds.
 */
#[test]
fn fillet_samples_and_derivatives_work_in_embedded_three_dimensions() {
    let space = linear_space(3);
    let start = space.position(vec![-10.0, 0.0, 0.0]).unwrap();
    let corner = space.position(vec![0.0, 0.0, 0.0]).unwrap();
    let end = space.position(vec![0.0, 6.0, 8.0]).unwrap();
    let fillet = CircularPath::fillet(&start, &corner, &end, 1.0, 100.0).unwrap();
    let mut midpoint = [0.0; 3];
    fillet.sample(0.5, &mut midpoint).unwrap();
    let diagonal = fillet.trim() * (1.0 - 1.0 / 2.0_f64.sqrt());
    assert!((midpoint[0] + diagonal).abs() < 1e-12);
    assert!((midpoint[1] - diagonal * 0.6).abs() < 1e-12);
    assert!((midpoint[2] - diagonal * 0.8).abs() < 1e-12);

    let entry = fillet.derivatives(0.0, 0).unwrap();
    let exit_y = fillet.derivatives(1.0, 1).unwrap();
    let exit_z = fillet.derivatives(1.0, 2).unwrap();
    assert!(entry.first > 0.0);
    assert!((exit_y.first / fillet.length().value() - 0.6).abs() < 1e-14);
    assert!((exit_z.first / fillet.length().value() - 0.8).abs() < 1e-14);
    let bounds = fillet.bounds(0).unwrap();
    assert!(bounds.first >= fillet.length().value());
    assert!(bounds.second >= fillet.length().value().powi(2) / fillet.radius());
}

/**
 * Keep a coordinate that is stationary on both adjoining lines exactly at
 * zero derivative bound throughout the constructed plane.
 */
#[test]
fn stationary_axis_has_exact_zero_geometric_bounds() {
    let space = linear_space(4);
    let start = space.position(vec![-5.0, 0.0, 0.0, 7.0]).unwrap();
    let corner = space.position(vec![0.0, 0.0, 0.0, 7.0]).unwrap();
    let end = space.position(vec![0.0, 3.0, 4.0, 7.0]).unwrap();
    let fillet = CircularPath::fillet(&start, &corner, &end, 0.5, 10.0).unwrap();
    let bounds = fillet.bounds(3).unwrap();
    assert_eq!(bounds.first, 0.0);
    assert_eq!(bounds.second, 0.0);
    let derivatives = fillet.derivatives(0.5, 3).unwrap();
    assert_eq!(derivatives.first, 0.0);
    assert_eq!(derivatives.second, 0.0);
    assert_eq!(derivatives.third, Some(0.0));
}

/**
 * Compare the analytical first and second derivatives against independent
 * centered finite differences at an interior progress value.
 */
#[test]
fn derivatives_match_finite_differences_and_analytical_midpoint() {
    let fillet = fillet_for_angle(PI / 2.0, 0.5, 100.0);
    let progress = 0.37;
    let step = 1e-4;
    let mut before = [0.0; 2];
    let mut current = [0.0; 2];
    let mut after = [0.0; 2];
    fillet.sample(progress - step, &mut before).unwrap();
    fillet.sample(progress, &mut current).unwrap();
    fillet.sample(progress + step, &mut after).unwrap();
    for axis in 0..2 {
        let derivatives = fillet.derivatives(progress, axis).unwrap();
        let numerical_first = (after[axis] - before[axis]) / (2.0 * step);
        let numerical_second = (after[axis] - 2.0 * current[axis] + before[axis]) / step.powi(2);
        assert!((derivatives.first - numerical_first).abs() < 2e-6);
        assert!((derivatives.second - numerical_second).abs() < 2e-6);
    }

    let midpoint = fillet.derivatives(0.5, 0).unwrap();
    let expected_second = -fillet.length().value().powi(2) / fillet.radius() / 2.0_f64.sqrt();
    assert!((midpoint.second - expected_second).abs() < 1e-12);
}

/**
 * Reject reversals, near-degenerate planes, zero arms, unsupported units,
 * and tolerances smaller than their coordinate-scale rounding margin.
 */
#[test]
fn fillet_rejects_unstable_or_unsupported_geometry() {
    let space = linear_space(2);
    let corner = space.position(vec![0.0, 0.0]).unwrap();
    let start = space.position(vec![-1.0, 0.0]).unwrap();
    for end in [
        space.position(vec![1.0, 0.0]).unwrap(),
        space.position(vec![-1.0, 1e-12]).unwrap(),
        corner.clone(),
    ] {
        assert!(matches!(
            CircularPath::fillet(&start, &corner, &end, 0.1, 0.1),
            Err(PlanningError::UnsupportedGeometry)
        ));
    }
    let near_line_end = space.position(vec![1.0, 1e-12]).unwrap();
    assert!(matches!(
        CircularPath::fillet(&start, &corner, &near_line_end, 0.1, 0.1),
        Err(PlanningError::UnsupportedGeometry)
    ));
    assert!(matches!(
        CircularPath::fillet(
            &start,
            &corner,
            &space.position(vec![0.0, 1.0]).unwrap(),
            1e-20,
            1.0
        ),
        Err(PlanningError::UnsupportedGeometry)
    ));

    let mixed = AxisSpace::builder()
        .linear("X")
        .rotary("C")
        .build()
        .unwrap();
    let mixed_start = mixed.position(vec![-1.0, 0.0]).unwrap();
    let mixed_corner = mixed.position(vec![0.0, 0.0]).unwrap();
    let mixed_end = mixed.position(vec![0.0, 1.0]).unwrap();
    assert!(matches!(
        CircularPath::fillet(&mixed_start, &mixed_corner, &mixed_end, 0.1, 0.1),
        Err(PlanningError::UnsupportedGeometry)
    ));
}

/**
 * A single projection lost orthogonality at vertex 1 of a 10,000-sided
 * regular polygon. Equal chords give an independent exact half-angle formula.
 */
#[test]
fn shallow_regular_polygon_fillet_retains_its_plane() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    for count in [1_000, 10_000, 100_000] {
        let turn = std::f64::consts::TAU / count as f64;
        let point = |index: usize| {
            let angle = index as f64 * turn;
            axes.position([100.0 * angle.cos(), 100.0 * angle.sin()])
                .unwrap()
        };
        for vertex in [1, 18, count / 8, count / 3] {
            let cap = 200.0 / count as f64;
            let arc = CircularPath::fillet(
                &point(vertex - 1),
                &point(vertex),
                &point(vertex + 1),
                0.01,
                cap,
            )
            .unwrap();
            assert!(arc.deviation_bound() <= 0.01);
            assert!(arc.trim() <= cap);
            // Chord subtraction loses O(eps/turn) in direction, hence
            // O(eps/turn²) relative to a small change in direction.
            let expected = cap / (0.5 * turn).tan();
            assert!((arc.radius() / expected - 1.0).abs() <= 32.0 * f64::EPSILON / turn.powi(2));
        }
    }
}
