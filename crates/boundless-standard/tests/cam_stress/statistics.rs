use std::time::{Duration, Instant};

use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, ForwardBackwardLookAhead, TrapezoidalProfileGenerator,
};

use super::workloads::Workload;

pub const CSV_HEADER: &str = "workload,programmed_blocks,generated_segments,successful_blends,protected_corners,required_stops,incompatible_tangent_stops,unrepresentable_tangent_stops,unexpected_blended_transition_stops,geometry_fallbacks,invalid_or_rejected_configurations,min_boundary_velocity,max_boundary_velocity,total_duration_ns,max_arc_to_source_polyline_distance,max_corner_to_arc_midpoint_distance,max_observed_velocity,max_observed_acceleration,physical_limits,source_order_errors,planning_elapsed_us";

/// Deterministic plan measurements for one generated workload.
pub struct Statistics {
    workload: &'static str,
    programmed_blocks: usize,
    generated_segments: usize,
    successful_blends: usize,
    protected_corners: usize,
    required_stops: usize,
    incompatible_tangent_stops: usize,
    unrepresentable_tangent_stops: usize,
    unexpected_stops: usize,
    geometry_fallbacks: usize,
    invalid_or_rejected: usize,
    minimum_boundary_velocity: Scalar,
    maximum_boundary_velocity: Scalar,
    total_duration_ns: u128,
    maximum_deviation: Scalar,
    maximum_corner_midpoint_distance: Scalar,
    maximum_velocity: Scalar,
    maximum_acceleration: Scalar,
    physical_limits: String,
    source_order_errors: usize,
    planning_elapsed_micros: u128,
}

impl Statistics {
    /**
     * Serialize one CSV row, quoting the semicolon-delimited per-axis limits.
     */
    pub fn csv_record(&self) -> String {
        format!(
            "{},{},{},{},{},{},{},{},{},{},{},{:.12},{:.12},{},{:.12},{:.12},{:.12},{:.12},\"{}\",{},{}",
            self.workload,
            self.programmed_blocks,
            self.generated_segments,
            self.successful_blends,
            self.protected_corners,
            self.required_stops,
            self.incompatible_tangent_stops,
            self.unrepresentable_tangent_stops,
            self.unexpected_stops,
            self.geometry_fallbacks,
            self.invalid_or_rejected,
            self.minimum_boundary_velocity,
            self.maximum_boundary_velocity,
            self.total_duration_ns,
            self.maximum_deviation,
            self.maximum_corner_midpoint_distance,
            self.maximum_velocity,
            self.maximum_acceleration,
            self.physical_limits,
            self.source_order_errors,
            self.planning_elapsed_micros,
        )
    }

    /**
     * Fail on invalid attribution, non-finite observations, or sampled physical-limit violations.
     */
    pub fn assert_valid(&self) {
        assert_eq!(
            self.invalid_or_rejected, 0,
            "{} rejected workload",
            self.workload
        );
        assert_eq!(
            self.source_order_errors, 0,
            "{} source ordering",
            self.workload
        );
        assert!(self.maximum_deviation.is_finite());
        assert!(self.maximum_corner_midpoint_distance.is_finite());
        assert!(self.maximum_velocity.is_finite());
        assert!(self.maximum_acceleration.is_finite());
        assert!(self.minimum_boundary_velocity >= 0.0);
        assert!(self.maximum_boundary_velocity >= self.minimum_boundary_velocity);
        assert_eq!(
            self.unexpected_stops, 0,
            "{} has a numerical stop adjacent to a blended transition",
            self.workload
        );
    }
}

/**
 * Plan one workload, sample geometry and profiles, and collect deterministic observations.
 */
pub fn run_workload(
    axes: &AxisSpace,
    workload: Workload,
) -> Result<Statistics, Box<dyn std::error::Error>> {
    let blocks = workload.blocks(axes)?;
    let limits = physical_limits(axes)?;
    let started = Instant::now();
    let geometry = PathPlanner::plan(
        &blocks,
        if workload.blend {
            &CircularBlendingStrategy
        } else {
            &boundless_standard::ExactPathStrategy
        },
    )?;
    let (plan, diagnostics) = MotionPlanner::new().plan_geometry_with_diagnostics(
        &geometry,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    let planning_elapsed_micros = started.elapsed().as_micros();
    for boundary in diagnostics
        .boundaries
        .iter()
        .filter(|boundary| boundary.condition == JunctionCondition::MandatoryStop)
    {
        assert_eq!(boundary.selected, 0.0, "mandatory stop must select rest");
    }

    let successful_blends = geometry
        .diagnostics()
        .iter()
        .filter(|diagnostic| matches!(diagnostic, CornerDiagnostic::Blended { .. }))
        .count();
    let geometry_fallbacks = geometry
        .diagnostics()
        .iter()
        .filter(|diagnostic| matches!(diagnostic, CornerDiagnostic::Fallback(_)))
        .count();
    let protected_corners = geometry
        .diagnostics()
        .iter()
        .filter(|diagnostic| matches!(diagnostic, CornerDiagnostic::Protected))
        .count();
    let required_stops = diagnostics
        .boundaries
        .iter()
        .filter(|boundary| boundary.condition == JunctionCondition::MandatoryStop)
        .count();
    let incompatible_tangent_stops = diagnostics
        .boundaries
        .iter()
        .filter(|boundary| boundary.condition == JunctionCondition::IncompatibleTangents)
        .count();
    let unrepresentable_tangent_stops = diagnostics
        .boundaries
        .iter()
        .filter(|boundary| boundary.condition == JunctionCondition::UnrepresentableTangent)
        .count();
    let unexpected_stops = diagnostics
        .boundaries
        .iter()
        .enumerate()
        .filter(|(index, boundary)| {
            boundary.selected == 0.0 && boundary_adjacent_to_blend(*index, &plan)
        })
        .count();
    let mut next_block = 0;
    for &source in geometry.sources() {
        match source {
            SegmentSource::Block(index) => {
                assert_eq!(index, next_block);
                next_block += 1;
            }
            SegmentSource::Transition { incoming, outgoing } => {
                assert_eq!((incoming + 1, outgoing), (next_block, next_block));
            }
        }
    }
    assert_eq!(next_block, blocks.len());
    assert_eq!(geometry.segments().len(), blocks.len() + successful_blends);
    if workload.name.starts_with("circle_") {
        assert_eq!(
            geometry.segments()[0].geometry().endpoints().0,
            geometry.segments().last().unwrap().geometry().endpoints().1
        );
        assert_eq!(
            successful_blends,
            if workload.blend { blocks.len() - 1 } else { 0 }
        );
    }
    let source_order_errors = geometry
        .sources()
        .iter()
        .enumerate()
        .filter(|(index, source)| plan.source(*index) != Some(**source))
        .count();
    let (maximum_deviation, maximum_corner_midpoint_distance) =
        measure_deviation(&geometry, &blocks)?;
    if workload.blend {
        assert!(
            maximum_deviation <= workload.blend_tolerance,
            "{} observed deviation {} beyond authorization {}",
            workload.name,
            maximum_deviation,
            workload.blend_tolerance
        );
        assert!(maximum_corner_midpoint_distance <= workload.blend_tolerance);
    }
    let (maximum_velocity, maximum_acceleration) = sample_physical_motion(&plan, &limits)?;
    let boundary_velocities = plan.boundary_velocities();
    let minimum_boundary_velocity = boundary_velocities
        .iter()
        .copied()
        .fold(Scalar::INFINITY, Scalar::min);
    let maximum_boundary_velocity = boundary_velocities.iter().copied().fold(0.0, Scalar::max);

    Ok(Statistics {
        workload: workload.name,
        programmed_blocks: blocks.len(),
        generated_segments: geometry.segments().len(),
        successful_blends,
        protected_corners,
        required_stops,
        incompatible_tangent_stops,
        unrepresentable_tangent_stops,
        unexpected_stops,
        geometry_fallbacks,
        invalid_or_rejected: 0,
        minimum_boundary_velocity,
        maximum_boundary_velocity,
        total_duration_ns: plan.duration().as_nanos(),
        maximum_deviation,
        maximum_corner_midpoint_distance,
        maximum_velocity,
        maximum_acceleration,
        physical_limits: limits
            .axis_space()
            .axes()
            .iter()
            .zip(limits.as_slice())
            .map(|(axis, limit)| {
                format!(
                    "{}:{:.3}/{:.3}/{:.3}",
                    axis.name(),
                    limit.max_velocity().unwrap_or(Scalar::INFINITY),
                    limit.max_acceleration().unwrap_or(Scalar::INFINITY),
                    limit.max_deceleration().unwrap_or(Scalar::INFINITY),
                )
            })
            .collect::<Vec<_>>()
            .join(";"),
        source_order_errors,
        planning_elapsed_micros,
    })
}

/**
 * Build unequal XYZ velocity, acceleration and deceleration limits.
 */
fn physical_limits(axes: &AxisSpace) -> Result<AxisKinematicLimits, KinematicError> {
    AxisKinematicLimits::builder(axes.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(75.0)?
                .with_acceleration(180.0)?
                .with_deceleration(145.0)?,
        )
        .axis(
            "Y",
            AxisKinematicLimit::default()
                .with_velocity(52.0)?
                .with_acceleration(120.0)?
                .with_deceleration(95.0)?,
        )
        .axis(
            "Z",
            AxisKinematicLimit::default()
                .with_velocity(24.0)?
                .with_acceleration(65.0)?
                .with_deceleration(48.0)?,
        )
        .build()
}

/**
 * Compare observed curve samples with the source polyline portions attributed to that segment.
 */
fn measure_deviation(
    geometry: &GeometricPlan,
    programmed: &[MotionBlock],
) -> Result<(Scalar, Scalar), Box<dyn std::error::Error>> {
    let mut maximum: Scalar = 0.0;
    let mut maximum_corner_midpoint: Scalar = 0.0;
    for (segment_index, block) in geometry.segments().iter().enumerate() {
        let source = geometry.sources()[segment_index];
        let references = match source {
            SegmentSource::Block(index) => vec![index],
            SegmentSource::Transition { incoming, outgoing } => vec![incoming, outgoing],
        };
        if let SegmentSource::Transition { incoming, .. } = source {
            let mut midpoint = vec![0.0; block.geometry().axis_space().dimension()];
            block.geometry().sample(0.5, &mut midpoint)?;
            let corner = programmed[incoming].geometry().endpoints().1;
            maximum_corner_midpoint = maximum_corner_midpoint.max(
                midpoint
                    .iter()
                    .zip(corner.as_slice())
                    .map(|(value, target)| (value - target).powi(2))
                    .sum::<Scalar>()
                    .sqrt(),
            );
        }
        for sample_index in 0..=8 {
            let progress = sample_index as Scalar / 8.0;
            let mut coordinates = vec![0.0; block.geometry().axis_space().dimension()];
            block.geometry().sample(progress, &mut coordinates)?;
            let distance = references
                .iter()
                .map(|&reference| {
                    distance_to_segment(&coordinates, programmed[reference].geometry().endpoints())
                })
                .fold(Scalar::INFINITY, Scalar::min);
            maximum = maximum.max(distance);
        }
    }
    Ok((maximum, maximum_corner_midpoint))
}

/**
 * Compute Euclidean point-to-segment distance in the XYZ coordinate space.
 */
fn distance_to_segment(point: &[Scalar], endpoints: (&Position, &Position)) -> Scalar {
    let (start, end) = endpoints;
    let direction: Vec<_> = start
        .as_slice()
        .iter()
        .zip(end.as_slice())
        .map(|(left, right)| right - left)
        .collect();
    let offset: Vec<_> = point
        .iter()
        .zip(start.as_slice())
        .map(|(value, origin)| value - origin)
        .collect();
    let denominator: Scalar = direction.iter().map(|value| value * value).sum();
    let projection: Scalar = offset
        .iter()
        .zip(&direction)
        .map(|(value, axis)| value * axis)
        .sum::<Scalar>()
        / denominator;
    let progress = projection.clamp(0.0, 1.0);
    point
        .iter()
        .zip(start.as_slice())
        .zip(&direction)
        .map(|((value, origin), axis)| (value - (origin + progress * axis)).powi(2))
        .sum::<Scalar>()
        .sqrt()
}

/**
 * Sample velocity and acceleration over each timed movement against per-axis configured bounds.
 */
fn sample_physical_motion(
    plan: &MotionPlan,
    limits: &AxisKinematicLimits,
) -> Result<(Scalar, Scalar), Box<dyn std::error::Error>> {
    let mut max_velocity: Scalar = 0.0;
    let mut max_acceleration: Scalar = 0.0;
    for (segment, movement) in plan.movements().iter().enumerate() {
        for sample_index in 0..=8 {
            let elapsed = Duration::from_nanos(
                (movement.duration().as_nanos() * sample_index as u128 / 8) as u64,
            );
            if let Some(velocity) = movement.commanded_velocity_at(elapsed)? {
                for (axis, observed) in velocity.axis_velocities().iter().enumerate() {
                    if let Some(value) = observed {
                        let magnitude = value.abs();
                        max_velocity = max_velocity.max(magnitude);
                        if let Some(cap) = limits.as_slice()[axis].max_velocity() {
                            assert!(magnitude <= cap * (1.0 + 128.0 * Scalar::EPSILON));
                        }
                    }
                }
            }
            if let Some(acceleration) = movement.axis_acceleration_at(elapsed)? {
                for (axis, value) in acceleration.iter().copied().enumerate() {
                    let magnitude = value.abs();
                    max_acceleration = max_acceleration.max(magnitude);
                    let limit = &limits.as_slice()[axis];
                    // Affine acceleration/deceleration follows the change in
                    // progress speed, including on negatively oriented axes.
                    // Curved projection reserves the tighter limit for both.
                    let up = limit.max_acceleration().unwrap();
                    let down = limit.max_deceleration().unwrap();
                    let cap =
                        if matches!(plan.source(segment), Some(SegmentSource::Transition { .. })) {
                            up.min(down)
                        } else if movement.profile_sample_at(elapsed)?.acceleration().unwrap() < 0.0
                        {
                            down
                        } else {
                            up
                        };
                    assert!(
                        magnitude <= cap * (1.0 + 128.0 * Scalar::EPSILON),
                        "segment {segment} axis {axis} acceleration {magnitude} > {cap}"
                    );
                }
            }
        }
    }
    Ok((max_velocity, max_acceleration))
}

/**
 * Identify both joins of each generated transition.
 */
fn boundary_adjacent_to_blend(index: usize, plan: &MotionPlan) -> bool {
    let (Some(left), Some(right)) = (
        index.checked_sub(1).and_then(|i| plan.source(i)),
        plan.source(index),
    ) else {
        return false;
    };
    matches!(left, SegmentSource::Transition { .. })
        || matches!(right, SegmentSource::Transition { .. })
}
