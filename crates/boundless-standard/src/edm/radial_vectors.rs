//! Prepare independent lines from one origin to an ordered ring of targets.

use boundless_sdk::{CircularArc, LinearPath, Path, Position, Scalar};
use std::{collections::HashSet, f64::consts::TAU};
use thiserror::Error;

/// Positive rotation goes from the first plane axis towards the second.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RadialDirection {
    Counterclockwise,
    Clockwise,
}

/// Absolute origin, ordered plane indices and optional perpendicular axis.
/// All coordinates and lengths are in millimeters. Phase is in radians.
#[derive(Clone, Debug)]
pub struct RadialVectorConfig {
    pub origin: Position,
    pub plane: [usize; 2],
    pub axial_axis: Option<usize>,
    pub axial_offset: Scalar,
    pub radius: Scalar,
    pub count: usize,
    pub phase: Scalar,
    pub direction: RadialDirection,
}

/// A failed preparation never publishes a partial set of paths.
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum RadialVectorError {
    #[error("expected positive count and radius, finite phase and finite axial offset")]
    InvalidParameters,
    #[error("expected distinct axes in a linear millimeter space and an axis for nonzero offset")]
    InvalidAxes,
    #[error("radial vector storage cannot be reserved")]
    Capacity,
    #[error("radial displacement or length is not representable")]
    Unrepresentable,
    #[error("multiple radial vectors share a represented endpoint")]
    DuplicateEndpoint,
}

/**
 * Prepare independent paths in angular order, starting at phase. The last
 * sample excludes the full turn. Clockwise order reverses the remaining
 * samples exactly. Storage and expected preparation time are O(count × axes).
 */
pub fn generate_radial_vectors(
    config: &RadialVectorConfig,
) -> Result<Vec<LinearPath>, RadialVectorError> {
    use RadialVectorError::*;
    let origin = &config.origin;
    let [x, y] = config.plane;
    let start = origin.as_slice();
    let count = config.count;
    if count == 0
        || !config.radius.is_finite()
        || config.radius <= 0.
        || !config.phase.is_finite()
        || !config.axial_offset.is_finite()
    {
        return Err(InvalidParameters);
    }
    if x == y
        || x >= start.len()
        || y >= start.len()
        || match config.axial_axis {
            Some(axis) => axis >= start.len() || config.plane.contains(&axis),
            None => config.axial_offset != 0.,
        }
    {
        return Err(InvalidAxes);
    }
    // A unit circle reuses the SDK's plane, unit and phase validation.
    // Its samples are directions only. Output consists entirely of lines.
    let center = origin
        .axis_space()
        .position(vec![0.; start.len()])
        .map_err(|_| InvalidAxes)?;
    let circle =
        CircularArc::new(center, config.plane, 1., config.phase, TAU).map_err(|_| InvalidAxes)?;
    let mut direction = vec![0.; start.len()];
    let mut template = start.to_vec();
    if let Some(axis) = config.axial_axis
        && config.axial_offset != 0.
    {
        template[axis] += config.axial_offset;
        if !template[axis].is_finite() || template[axis] == start[axis] {
            return Err(Unrepresentable);
        }
    }
    if !config.radius.hypot(config.axial_offset).is_finite() {
        return Err(Unrepresentable);
    }

    // Above 2^53 adjacent indices cannot all be converted exactly.
    if count as u128 > 1_u128 << Scalar::MANTISSA_DIGITS {
        return Err(Capacity);
    }
    let mut paths = Vec::new();
    paths.try_reserve_exact(count).map_err(|_| Capacity)?;
    let mut seen = HashSet::new();
    seen.try_reserve(count).map_err(|_| Capacity)?;

    for i in 0..count {
        let index = match config.direction {
            RadialDirection::Clockwise if i != 0 => count - i,
            _ => i,
        };
        circle
            .sample(index as Scalar / count as Scalar, &mut direction)
            .map_err(|_| Unrepresentable)?;
        let [cos, sin] = [direction[x], direction[y]];
        let mut end = template.clone();
        end[x] = config.radius.mul_add(cos, start[x]);
        end[y] = config.radius.mul_add(sin, start[y]);
        // An axial displacement must not hide a lost radial component.
        // Allow only the roundoff of rotating a unit direction at a pole.
        if (end[x] == start[x] && cos.abs() > 8. * Scalar::EPSILON)
            || (end[y] == start[y] && sin.abs() > 8. * Scalar::EPSILON)
        {
            return Err(Unrepresentable);
        }
        // Only plane coordinates vary. Signed zeros identify the same point.
        let key = config.plane.map(|axis| {
            if end[axis] == 0. {
                0
            } else {
                end[axis].to_bits()
            }
        });
        if !seen.insert(key) {
            return Err(DuplicateEndpoint);
        }
        let target = origin
            .axis_space()
            .position(end)
            .map_err(|_| Unrepresentable)?;
        let line = LinearPath::new(origin.clone(), target).map_err(|_| InvalidAxes)?;
        let length = line
            .euclidean_length()
            .map_err(|_| Unrepresentable)?
            .value();
        let mut delta = line
            .endpoints()
            .1
            .as_slice()
            .iter()
            .zip(start)
            .map(|(b, a)| b - a);
        if length == 0. || delta.any(|d| d != 0. && d / length == 0.) {
            return Err(Unrepresentable);
        }
        paths.push(line);
    }
    Ok(paths)
}
