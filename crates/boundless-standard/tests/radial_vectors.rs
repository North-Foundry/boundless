use std::{collections::HashSet, time::Duration};

use boundless_sdk::{
    AxisConfig, AxisKind, AxisKinematicLimit, AxisKinematicLimits, AxisSpace, AxisUnit,
    ReactiveLinearPath,
};
use boundless_standard::edm::{
    RadialDirection, RadialVectorConfig, RadialVectorError, generate_radial_vectors,
};

/**
 * Build a space with three linear axes in Cartesian order.
 */
fn xyz_space() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap()
}

/**
 * Construct the default planar configuration used by the geometry checks.
 */
fn config() -> RadialVectorConfig {
    RadialVectorConfig {
        origin: xyz_space().position([0.0; 3]).unwrap(),
        plane: [0, 1],
        axial_axis: None,
        axial_offset: 0.0,
        radius: 5.0,
        count: 4,
        phase: 0.0,
        direction: RadialDirection::Counterclockwise,
    }
}

/**
 * Compare finite coordinates using a scale appropriate to the geometry.
 */
fn close(actual: f64, expected: f64, scale: f64) {
    assert!(
        actual.is_finite()
            && expected.is_finite()
            && (actual - expected).abs() <= 64.0 * f64::EPSILON * scale,
        "{actual:e} != {expected:e} at scale {scale:e}"
    );
}

/**
 * Check ordered endpoints, exact common origins, inactive coordinates and
 * lengths for a Cartesian configuration.
 */
fn check_geometry(configuration: &RadialVectorConfig, sign: f64) {
    let paths = generate_radial_vectors(configuration).unwrap();
    assert_eq!(paths.len(), configuration.count);
    let origin = configuration.origin.as_slice();
    let [first, second] = configuration.plane;
    let scale = configuration.radius.max(configuration.axial_offset.abs());
    let length = configuration.radius.hypot(configuration.axial_offset);
    for (index, path) in paths.iter().enumerate() {
        let (start, target) = path.endpoints();
        assert_eq!(
            start
                .as_slice()
                .iter()
                .map(|value| value.to_bits())
                .collect::<Vec<_>>(),
            origin
                .iter()
                .map(|value| value.to_bits())
                .collect::<Vec<_>>()
        );
        let angle = configuration.phase
            + sign * std::f64::consts::TAU * index as f64 / configuration.count as f64;
        let (sin, cos) = angle.sin_cos();
        let target = target.as_slice();
        close(
            target[first] - origin[first],
            configuration.radius * cos,
            scale,
        );
        close(
            target[second] - origin[second],
            configuration.radius * sin,
            scale,
        );
        for axis in 0..origin.len() {
            if axis == first || axis == second {
                continue;
            }
            if configuration.axial_axis == Some(axis) {
                close(
                    target[axis] - origin[axis],
                    configuration.axial_offset,
                    scale,
                );
            } else {
                assert_eq!(target[axis].to_bits(), origin[axis].to_bits());
            }
        }
        let measured = origin
            .iter()
            .zip(target)
            .fold(0.0_f64, |norm, (&start, &end)| norm.hypot(end - start));
        close(measured, length, length);
        close(path.euclidean_length().unwrap().value(), length, length);
        assert!(measured > 0.0);
    }
    let mut endpoints = HashSet::new();
    for path in &paths {
        let key: Vec<_> = path
            .endpoints()
            .1
            .as_slice()
            .iter()
            .map(|&value| if value == 0.0 { 0 } else { value.to_bits() })
            .collect();
        assert!(endpoints.insert(key), "duplicate endpoint");
    }
}

/**
 * Exercise planar and conical planes, both axial signs, and common origins.
 */
#[test]
fn cartesian_planes_and_offsets() {
    check_geometry(&config(), 1.0);
    for (plane, axial_axis) in [([0, 1], 2), ([0, 2], 1), ([1, 2], 0)] {
        for axial_offset in [-10.0, 0.0, 10.0] {
            let mut configuration = config();
            configuration.plane = plane;
            configuration.axial_axis = Some(axial_axis);
            configuration.axial_offset = axial_offset;
            configuration.origin = xyz_space().position([3.0, -7.0, 12.0]).unwrap();
            check_geometry(&configuration, 1.0);
        }
    }
}

/**
 * Check uniform angular spacing, phase and direction for multiple counts.
 */
#[test]
fn counts_phase_and_orientation() {
    for count in [1, 4, 7, 8, 32, 1024] {
        for phase in [0.0, 0.37, -2.1, 8.0] {
            for sign in [-1.0, 1.0] {
                let mut configuration = config();
                configuration.count = count;
                configuration.phase = phase;
                configuration.direction = if sign < 0.0 {
                    RadialDirection::Clockwise
                } else {
                    RadialDirection::Counterclockwise
                };
                check_geometry(&configuration, sign);
            }
        }
    }
}

/**
 * Check ordered, noncontiguous axes and preserve unrelated coordinates.
 */
#[test]
fn noncontiguous_ordered_axes() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("other")
        .linear("Y")
        .linear("held")
        .linear("Z")
        .build()
        .unwrap();
    let mut configuration = config();
    configuration.origin = space.position([2.0, 33.0, -4.0, 99.0, 7.0]).unwrap();
    configuration.plane = [4, 0];
    configuration.axial_axis = Some(2);
    configuration.axial_offset = -3.0;
    configuration.phase = 0.25;
    check_geometry(&configuration, 1.0);
}

/**
 * Compare independently generated endpoints bit for bit.
 */
#[test]
fn generation_is_deterministic() {
    let mut configuration = config();
    configuration.count = 32;
    configuration.phase = 0.71;
    configuration.axial_axis = Some(2);
    configuration.axial_offset = -7.0;
    let first = generate_radial_vectors(&configuration).unwrap();
    let second = generate_radial_vectors(&configuration).unwrap();
    for (a, b) in first.iter().zip(&second) {
        for (left, right) in [
            (a.endpoints().0, b.endpoints().0),
            (a.endpoints().1, b.endpoints().1),
        ] {
            assert!(
                left.as_slice()
                    .iter()
                    .zip(right.as_slice())
                    .all(|(x, y)| x.to_bits() == y.to_bits())
            );
        }
    }
}

/**
 * Reject invalid counts, radii, angles, offsets and axis selections.
 */
#[test]
fn invalid_parameters_are_rejected() {
    let mut configuration = config();
    configuration.count = 0;
    assert!(generate_radial_vectors(&configuration).is_err());
    configuration.count = usize::MAX;
    assert!(generate_radial_vectors(&configuration).is_err());
    configuration.count = 4;
    for radius in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        configuration.radius = radius;
        assert!(generate_radial_vectors(&configuration).is_err());
    }
    configuration.radius = 5.0;
    for phase in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        configuration.phase = phase;
        assert!(generate_radial_vectors(&configuration).is_err());
    }
    configuration.phase = 0.0;
    configuration.axial_axis = Some(2);
    for offset in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        configuration.axial_offset = offset;
        assert!(generate_radial_vectors(&configuration).is_err());
    }
    configuration.axial_offset = 1.0;
    configuration.axial_axis = None;
    assert!(generate_radial_vectors(&configuration).is_err());
    configuration.axial_offset = 0.0;
    for plane in [[0, 0], [1, 1], [0, 3], [usize::MAX, 1]] {
        configuration.plane = plane;
        assert!(generate_radial_vectors(&configuration).is_err());
    }
    configuration.plane = [0, 1];
    for axis in [0, 1, 3, usize::MAX] {
        configuration.axial_axis = Some(axis);
        assert!(generate_radial_vectors(&configuration).is_err());
    }
}

/**
 * Reject participating axes with incompatible kinds or coordinate units.
 */
#[test]
fn incompatible_axes_are_rejected() {
    let space = AxisSpace::builder()
        .linear("X")
        .rotary("A")
        .linear("Z")
        .axis(AxisConfig::new(
            "other",
            AxisKind::Linear,
            AxisUnit::custom("m").unwrap(),
        ))
        .generic("G", "mm")
        .build()
        .unwrap();
    let mut configuration = config();
    configuration.origin = space.position([0.0; 5]).unwrap();
    for axis in [1, 3, 4] {
        configuration.plane = [0, axis];
        assert!(generate_radial_vectors(&configuration).is_err());
        configuration.plane = [0, 2];
        configuration.axial_axis = Some(axis);
        configuration.axial_offset = 1.0;
        assert!(generate_radial_vectors(&configuration).is_err());
        configuration.axial_axis = None;
        configuration.axial_offset = 0.0;
    }
}

/**
 * Check representable small and large radii and reject overflow or collapse.
 */
#[test]
fn numerical_extremes() {
    for radius in [1e-150, 1e150] {
        let mut configuration = config();
        configuration.radius = radius;
        configuration.axial_axis = Some(2);
        configuration.axial_offset = -radius;
        configuration.count = 8;
        check_geometry(&configuration, 1.0);
    }
    let mut configuration = config();
    configuration.origin = xyz_space().position([f64::MAX, 0.0, 0.0]).unwrap();
    configuration.radius = f64::MAX;
    assert!(generate_radial_vectors(&configuration).is_err());

    configuration.origin = xyz_space().position([1e16, 1e16, 0.0]).unwrap();
    configuration.radius = 0.1;
    configuration.axial_axis = Some(2);
    configuration.axial_offset = 1.0;
    assert!(generate_radial_vectors(&configuration).is_err());

    configuration.axial_axis = None;
    configuration.axial_offset = 0.0;
    configuration.count = 1;
    assert!(generate_radial_vectors(&configuration).is_err());

    configuration.origin = xyz_space().position([0.0, 0.0, 1e16]).unwrap();
    configuration.radius = 5.0;
    configuration.axial_axis = Some(2);
    configuration.axial_offset = 0.1;
    assert!(generate_radial_vectors(&configuration).is_err());

    configuration.origin = xyz_space().position([0.0; 3]).unwrap();
    configuration.radius = f64::MAX;
    configuration.axial_offset = f64::MAX;
    assert!(generate_radial_vectors(&configuration).is_err());
}

/**
 * Preserve angular steps even when adding them directly to the phase would
 * round them away.
 */
#[test]
fn large_finite_phase_preserves_spacing() {
    for phase in [1e100, -1e100, f64::MAX] {
        let mut configuration = config();
        configuration.phase = phase;
        configuration.count = 32;
        let paths = generate_radial_vectors(&configuration).unwrap();
        let (phase_sin, phase_cos) = phase.sin_cos();
        for (index, path) in paths.iter().enumerate() {
            let (step_sin, step_cos) = (std::f64::consts::TAU * index as f64 / 32.0).sin_cos();
            let target = path.endpoints().1.as_slice();
            close(
                target[0],
                5.0 * (phase_cos * step_cos - phase_sin * step_sin),
                5.0,
            );
            close(
                target[1],
                5.0 * (phase_sin * step_cos + phase_cos * step_sin),
                5.0,
            );
        }
    }
}

/**
 * Check the duplicate endpoint error when rounding merges two targets.
 */
#[test]
fn rounded_duplicate_reports_duplicate_endpoint() {
    let mut configuration = config();
    configuration.origin = xyz_space().position([1e16, 1e16, 0.0]).unwrap();
    configuration.radius = 2.616;
    configuration.count = 8;
    configuration.phase = std::f64::consts::FRAC_PI_8;
    assert!(matches!(
        generate_radial_vectors(&configuration),
        Err(RadialVectorError::DuplicateEndpoint)
    ));
}

/**
 * Reject duplicate endpoints even when every cyclic neighbor is distinct.
 * At this translation binary64 rounds the third and sixth planar points
 * to the same coordinates.
 */
#[test]
fn nonadjacent_rounded_endpoints_are_rejected() {
    let mut configuration = config();
    configuration.origin = xyz_space().position([1e16, 1e16, 0.0]).unwrap();
    configuration.radius = 1.2;
    configuration.count = 6;
    configuration.phase = 0.1;
    configuration.axial_axis = Some(2);
    configuration.axial_offset = 1.0;
    let origin = configuration.origin.as_slice();
    let points: Vec<_> = (0..configuration.count)
        .map(|index| {
            let angle = configuration.phase + std::f64::consts::TAU * index as f64 / 6.0;
            [
                origin[0] + configuration.radius * angle.cos(),
                origin[1] + configuration.radius * angle.sin(),
            ]
        })
        .collect();
    for index in 0..points.len() {
        assert_ne!(points[index], points[(index + 1) % points.len()]);
    }
    assert_eq!(points[2], points[5]);
    assert!(generate_radial_vectors(&configuration).is_err());
}

/**
 * Prepare and sample each generated line with the existing reactive source.
 */
#[test]
fn generated_lines_are_reactive() {
    let mut configuration = config();
    configuration.count = 8;
    configuration.axial_axis = Some(2);
    configuration.axial_offset = -10.0;
    let limit = AxisKinematicLimit::new(Some(2.0), Some(4.0), Some(4.0), Some(20.0)).unwrap();
    let limits =
        AxisKinematicLimits::new(configuration.origin.axis_space().clone(), [limit; 3]).unwrap();
    for path in generate_radial_vectors(&configuration).unwrap() {
        let expected = 5.0_f64.hypot(10.0);
        let mut motion = ReactiveLinearPath::new(path, &limits).unwrap();
        close(motion.length().value(), expected, expected);
        let state = motion.tick(1.0, Duration::from_millis(1)).unwrap();
        assert!(state.position > 0.0);
        assert_eq!(motion.axes().len(), 3);
    }
}
