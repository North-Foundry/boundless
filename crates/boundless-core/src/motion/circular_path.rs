use boundless_math::{Scalar, stable_norm};

use crate::{
    ArcLengthPath, AxisKind, AxisUnit, DerivativeBounds, MotionError, Path, PathDerivatives,
    PathLength, PlanningError, Position, validate_path_sample,
};

/// A circular fillet parameterized by normalized physical arc length.
#[derive(Clone, Debug)]
pub struct CircularPath {
    start: Position,
    target: Position,
    normal: Vec<Scalar>,
    incoming: Vec<Scalar>,
    outgoing: Vec<Scalar>,
    radius: Scalar,
    trim: Scalar,
    angle: Scalar,
    deviation_bound: Scalar,
    length: PathLength,
    bounds: Vec<DerivativeBounds>,
}

impl CircularPath {
    /**
     * Construct a circular transition tangent to the two untrimmed linear
     * neighbors. Tolerance and trim cap are distances in millimeters. The
     * ideal-geometry Hausdorff bound is `radius * (sec(angle / 2) - 1)`.
     *
     * The certified deviation is the symmetric Hausdorff distance between
     * the fillet arc and the two replaced arms, plus a coordinate-scale
     * floating-point margin. Unsupported, degenerate, non-linear, or
     * numerically unstable geometry is reported as `UnsupportedGeometry`.
     */
    pub fn fillet(
        start: &Position,
        corner: &Position,
        end: &Position,
        tolerance: Scalar,
        max_trim: Scalar,
    ) -> Result<Self, PlanningError> {
        if !start.axis_space().is_compatible(corner.axis_space())
            || !start.axis_space().is_compatible(end.axis_space())
            || !is_linear_millimeter_space(start)
            || !tolerance.is_finite()
            || tolerance <= 0.0
            || !max_trim.is_finite()
            || max_trim <= 0.0
        {
            return Err(PlanningError::UnsupportedGeometry);
        }

        let start_coordinates = start.as_slice();
        let corner_coordinates = corner.as_slice();
        let end_coordinates = end.as_slice();
        let incoming_delta = checked_difference(corner_coordinates, start_coordinates)?;
        let outgoing_delta = checked_difference(end_coordinates, corner_coordinates)?;
        let incoming_length = stable_norm(&incoming_delta);
        let outgoing_length = stable_norm(&outgoing_delta);
        if !incoming_length.is_finite()
            || !outgoing_length.is_finite()
            || incoming_length == 0.0
            || outgoing_length == 0.0
        {
            return Err(PlanningError::UnsupportedGeometry);
        }
        let incoming = scale(&incoming_delta, 1.0 / incoming_length)?;
        let outgoing = scale(&outgoing_delta, 1.0 / outgoing_length)?;
        let cosine = checked_dot(&incoming, &outgoing)?.clamp(-1.0, 1.0);
        let mut normal_component = subtract_scaled(&outgoing, &incoming, cosine)?;
        // The first projection leaves O(epsilon) parallel leakage. Normalizing
        // immediately would amplify it by 1/sin(angle) on shallow CAM turns.
        // Reproject while the component is still unscaled. This second pass
        // reduces the leakage to O(epsilon * sin(angle)) without relaxing
        // the orthogonality or reconstructed-tangent checks below.
        let leakage = checked_dot(&normal_component, &incoming)?;
        for (coordinate, &direction) in normal_component.iter_mut().zip(&incoming) {
            *coordinate = (-direction).mul_add(leakage, *coordinate);
        }
        let sine = stable_norm(&normal_component);
        if !sine.is_finite() || sine <= 32.0 * Scalar::EPSILON.sqrt() {
            return Err(PlanningError::UnsupportedGeometry);
        }
        let angle = sine.atan2(cosine);
        let half_angle = angle * 0.5;
        let tangent_half = half_angle.tan();
        let cosine_half = half_angle.cos();
        let stable_deviation_factor = 2.0 * (angle * 0.25).sin().powi(2) / cosine_half;
        if !angle.is_finite()
            || !tangent_half.is_finite()
            || tangent_half <= 0.0
            || !stable_deviation_factor.is_finite()
            || stable_deviation_factor <= 0.0
        {
            return Err(PlanningError::UnsupportedGeometry);
        }

        let coordinate_scale = start_coordinates
            .iter()
            .chain(corner_coordinates)
            .chain(end_coordinates)
            .fold(1.0_f64, |scale, coordinate| scale.max(coordinate.abs()));
        let dimension_factor = (start_coordinates.len() as Scalar).sqrt();
        let roundoff_margin = 64.0 * Scalar::EPSILON * coordinate_scale * dimension_factor / sine;
        let available_tolerance = tolerance - roundoff_margin;
        if !roundoff_margin.is_finite() || available_tolerance <= 0.0 {
            return Err(PlanningError::UnsupportedGeometry);
        }
        let tolerance_radius = available_tolerance / stable_deviation_factor;
        let available_trim = max_trim.min(incoming_length).min(outgoing_length);
        let trim_radius = available_trim / tangent_half;
        let tolerance_radius = tolerance_radius * (1.0 - 32.0 * Scalar::EPSILON);
        let radius = tolerance_radius.min(trim_radius.next_down());
        let trim = radius * tangent_half;
        let deviation_bound = radius * stable_deviation_factor + roundoff_margin;
        let arc_length = radius * angle;
        if !radius.is_finite()
            || radius <= 0.0
            || !trim.is_finite()
            || trim <= 0.0
            || trim > available_trim
            || !deviation_bound.is_finite()
            || deviation_bound > tolerance
            || !arc_length.is_finite()
            || arc_length <= 0.0
        {
            return Err(PlanningError::UnsupportedGeometry);
        }

        let normal = scale(&normal_component, 1.0 / sine)?;
        let orthogonality = checked_dot(&incoming, &normal)?.abs();
        let normal_norm = stable_norm(&normal);
        let orthogonality_limit = 128.0 * Scalar::EPSILON * dimension_factor.max(1.0);
        if !normal_norm.is_finite()
            || (normal_norm - 1.0).abs() > orthogonality_limit
            || orthogonality > orthogonality_limit
        {
            return Err(PlanningError::UnsupportedGeometry);
        }
        let mut tangent_start = Vec::with_capacity(incoming.len());
        for index in 0..incoming.len() {
            let tangent_coordinate = corner_coordinates[index] - incoming[index] * trim;
            if !tangent_coordinate.is_finite() {
                return Err(PlanningError::UnsupportedGeometry);
            }
            tangent_start.push(tangent_coordinate);
        }
        let start = start
            .axis_space()
            .position(tangent_start)
            .map_err(MotionError::from)?;
        let target_coordinates = corner_coordinates
            .iter()
            .zip(&outgoing)
            .map(|(&coordinate, &direction)| coordinate + direction * trim)
            .collect::<Vec<_>>();
        if target_coordinates
            .iter()
            .any(|coordinate| !coordinate.is_finite())
        {
            return Err(PlanningError::UnsupportedGeometry);
        }
        // Treat the represented plane as a linear map of an ideal 2D
        // fillet. Its maximum stretch is bounded by the square root of the
        // largest absolute row sum of its Gram matrix.
        let stretch = (checked_dot(&incoming, &incoming)?.max(checked_dot(&normal, &normal)?)
            + orthogonality)
            .sqrt();
        let (phase_sine, phase_cosine) = angle.sin_cos();
        let mut corner_error: Scalar = 0.0;
        let mut endpoint_error: Scalar = 0.0;
        let mut tangent_error: Scalar = 0.0;
        for i in 0..incoming.len() {
            let ideal_corner = incoming[i].mul_add(trim, start.as_slice()[i]);
            let tangent = incoming[i].mul_add(phase_cosine, normal[i] * phase_sine);
            let ideal_end = tangent.mul_add(trim, ideal_corner);
            corner_error = corner_error.hypot(ideal_corner - corner_coordinates[i]);
            endpoint_error = endpoint_error.hypot(ideal_end - target_coordinates[i]);
            tangent_error = tangent_error.hypot(tangent - outgoing[i]);
        }
        // Under linear interpolation the arm error cannot exceed the worse
        // endpoint error. Independently recompute the ideal Hausdorff bound
        // from the actual trim using a rationalized hypotenuse difference.
        let hypotenuse = radius.hypot(trim);
        let distance = trim * (trim / hypotenuse) / (1.0 + radius / hypotenuse);
        let verified =
            stretch * distance + corner_error.max(endpoint_error) + 0.5 * roundoff_margin;
        if !hypotenuse.is_finite()
            || !verified.is_finite()
            || verified > deviation_bound
            || !tangent_error.is_finite()
            || tangent_error > orthogonality_limit
            || start == *corner
            || target_coordinates == corner_coordinates
            || start.as_slice() == target_coordinates
        {
            return Err(PlanningError::UnsupportedGeometry);
        }
        let target = start
            .axis_space()
            .position(target_coordinates)
            .map_err(MotionError::from)?;
        let length = PathLength::new(arc_length, AxisUnit::Millimeters)?;
        let inflation = 1.0 + 64.0 * Scalar::EPSILON * incoming.len() as Scalar / sine;
        let mut bounds = Vec::with_capacity(incoming.len());
        for i in 0..incoming.len() {
            let amplitude = incoming[i].hypot(normal[i]).max(outgoing[i].abs());
            let first = arc_length * amplitude * inflation;
            let second = arc_length * angle * amplitude * inflation;
            if !first.is_finite()
                || !second.is_finite()
                || (amplitude != 0.0 && (!first.is_normal() || !second.is_normal()))
            {
                return Err(PlanningError::UnsupportedGeometry);
            }
            bounds.push(DerivativeBounds { first, second });
        }
        Ok(Self {
            bounds,
            start,
            target,
            normal,
            incoming,
            outgoing,
            radius,
            trim,
            angle,
            deviation_bound,
            length,
        })
    }

    /**
     * Return the circle radius in millimeters.
     */
    pub fn radius(&self) -> Scalar {
        self.radius
    }

    /**
     * Return the equal distance trimmed from each linear neighbor.
     */
    pub fn trim(&self) -> Scalar {
        self.trim
    }

    /**
     * Return the conservative symmetric deviation bound in millimeters.
     */
    pub fn deviation_bound(&self) -> Scalar {
        self.deviation_bound
    }

    /**
     * Borrow the exact entry tangency point.
     */
    pub fn start(&self) -> &Position {
        &self.start
    }

    /**
     * Borrow the exact exit tangency point.
     */
    pub fn target(&self) -> &Position {
        &self.target
    }
}

impl Path for CircularPath {
    /**
     * Return the validated homogeneous linear axis space.
     */
    fn axis_space(&self) -> &crate::AxisSpace {
        self.start.axis_space()
    }

    /**
     * Return the certified arc-length interface for direct diagnostics.
     */
    fn arc_length_path(&self) -> Option<&dyn ArcLengthPath> {
        Some(self)
    }

    /**
     * Evaluate the circular arc without allocating, preserving exact
     * tangency-point coordinates at its endpoints.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(self.axis_space(), progress, output)?;
        if progress == 0.0 {
            output.copy_from_slice(self.start.as_slice());
            return Ok(());
        }
        if progress == 1.0 {
            output.copy_from_slice(self.target.as_slice());
            return Ok(());
        }
        let phase = self.angle * progress;
        let tangent_weight = phase.sin();
        let normal_weight = 2.0 * (phase * 0.5).sin().powi(2);
        for (index, coordinate) in output.iter_mut().enumerate() {
            *coordinate = self.start.as_slice()[index]
                + self.radius
                    * (self.incoming[index] * tangent_weight + self.normal[index] * normal_weight);
            if !coordinate.is_finite() {
                return Err(MotionError::NonFiniteCoordinate { index });
            }
        }
        Ok(())
    }
}

impl ArcLengthPath for CircularPath {
    /**
     * Return the exact circular arc length in millimeters.
     */
    fn length(&self) -> PathLength {
        self.length.clone()
    }

    /**
     * Return axis-coordinate derivatives with respect to normalized arc
     * progress. The derivatives retain original line directions at both
     * junctions to avoid rounding-induced tangent discontinuities.
     */
    fn derivatives(&self, progress: Scalar, axis: usize) -> Result<PathDerivatives, MotionError> {
        validate_axis_progress(self, progress, axis)?;
        let phase = self.angle * progress;
        let (sine, cosine) = phase.sin_cos();
        let tangent = if progress == 0.0 {
            self.incoming[axis]
        } else if progress == 1.0 {
            self.outgoing[axis]
        } else {
            self.incoming[axis] * cosine + self.normal[axis] * sine
        };
        let first = self.length.value() * tangent;
        let second = (self.length.value() * self.angle)
            * (-self.incoming[axis] * sine + self.normal[axis] * cosine);
        // Scale the axis projection before the squared angle. An optional
        // third derivative can overflow even when both required terms fit.
        let third = -(self.angle * self.angle) * first;
        if !first.is_finite() || !second.is_finite() {
            return Err(MotionError::NonFiniteCoordinate { index: axis });
        }
        Ok(PathDerivatives {
            first,
            second,
            third: third.is_finite().then_some(third),
        })
    }

    /**
     * Return global conservative first and second derivative bounds for one
     * axis over the entire normalized arc.
     */
    fn bounds(&self, axis: usize) -> Result<DerivativeBounds, MotionError> {
        if axis >= self.axis_space().dimension() {
            return Err(MotionError::Axis(crate::AxisError::InvalidAxisId(axis)));
        }
        Ok(self.bounds[axis])
    }
}

/**
 * Require every axis to be linear and measured in millimeters.
 */
pub(super) fn is_linear_millimeter_space(position: &Position) -> bool {
    position
        .axis_space()
        .axes()
        .iter()
        .all(|axis| axis.kind() == AxisKind::Linear && *axis.unit() == AxisUnit::Millimeters)
}

/**
 * Subtract coordinate arrays while rejecting any unrepresentable difference.
 */
fn checked_difference(left: &[Scalar], right: &[Scalar]) -> Result<Vec<Scalar>, PlanningError> {
    left.iter()
        .zip(right)
        .map(|(&left, &right)| {
            let difference = left - right;
            difference
                .is_finite()
                .then_some(difference)
                .ok_or(PlanningError::UnsupportedGeometry)
        })
        .collect()
}

/**
 * Scale a vector and reject non-finite intermediate or output values.
 */
fn scale(vector: &[Scalar], factor: Scalar) -> Result<Vec<Scalar>, PlanningError> {
    vector
        .iter()
        .map(|component| {
            let result = component * factor;
            result
                .is_finite()
                .then_some(result)
                .ok_or(PlanningError::UnsupportedGeometry)
        })
        .collect()
}

/**
 * Compute a checked component-ordered dot product using fused accumulation.
 */
fn checked_dot(left: &[Scalar], right: &[Scalar]) -> Result<Scalar, PlanningError> {
    let result = left
        .iter()
        .zip(right)
        .fold(0.0, |sum, (&left, &right)| left.mul_add(right, sum));
    result
        .is_finite()
        .then_some(result)
        .ok_or(PlanningError::UnsupportedGeometry)
}

/**
 * Compute `vector - direction * factor`, rejecting unrepresentable values.
 */
fn subtract_scaled(
    vector: &[Scalar],
    direction: &[Scalar],
    factor: Scalar,
) -> Result<Vec<Scalar>, PlanningError> {
    vector
        .iter()
        .zip(direction)
        .map(|(&component, &direction)| {
            let result = (-direction).mul_add(factor, component);
            result
                .is_finite()
                .then_some(result)
                .ok_or(PlanningError::UnsupportedGeometry)
        })
        .collect()
}

/**
 * Validate normalized progress and axis selection for analytical geometry.
 */
fn validate_axis_progress(
    path: &CircularPath,
    progress: Scalar,
    axis: usize,
) -> Result<(), MotionError> {
    if !(0.0..=1.0).contains(&progress) {
        return Err(MotionError::InvalidProgress(progress));
    }
    if axis >= path.axis_space().dimension() {
        return Err(MotionError::Axis(crate::AxisError::InvalidAxisId(axis)));
    }
    Ok(())
}
