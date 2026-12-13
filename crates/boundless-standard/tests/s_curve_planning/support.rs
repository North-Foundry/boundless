use boundless_sdk::prelude::*;
use boundless_standard::{ForwardBackwardLookAhead, SCurveMotionLaw};

/// Shared fallible result type for the planning integration tests.
pub(crate) type TestResult<T = ()> = Result<T, Box<dyn std::error::Error>>;

/**
 * Build a linear-axis space while preserving the supplied axis order.
 */
pub(crate) fn make_axes(names: &[String]) -> TestResult<AxisSpace> {
    let mut builder = AxisSpace::builder();
    for name in names {
        builder = builder.linear(name.clone());
    }
    Ok(builder.build()?)
}

/**
 * Configure per-axis velocity, acceleration, deceleration, and jerk limits.
 */
pub(crate) fn limits(
    axes: &AxisSpace,
    names: &[String],
    values: &[(Scalar, Scalar, Scalar, Scalar)],
) -> TestResult<AxisKinematicLimits> {
    assert_eq!(names.len(), values.len());
    let mut builder = AxisKinematicLimits::builder(axes.clone());
    for (name, &(velocity, acceleration, deceleration, jerk)) in names.iter().zip(values) {
        let limit = AxisKinematicLimit::default()
            .with_velocity(velocity)?
            .with_acceleration(acceleration)?
            .with_deceleration(deceleration)?
            .with_jerk(jerk)?;
        builder = builder.axis(name.clone(), limit);
    }
    Ok(builder.build()?)
}

/**
 * Build connected linear blocks with millimeters-per-second feed requests.
 */
pub(crate) fn blocks(
    axes: &AxisSpace,
    points: &[Vec<Scalar>],
    feeds: &[Scalar],
) -> TestResult<Vec<MotionBlock>> {
    assert_eq!(points.len(), feeds.len() + 1);
    let mut result = Vec::with_capacity(feeds.len());
    for (pair, &feed) in points.windows(2).zip(feeds) {
        let start = axes.position(pair[0].clone())?;
        let end = axes.position(pair[1].clone())?;
        result.push(MotionBlock::new(
            LinearPath::new(start, end)?,
            FeedRate::millimeters_per_second(feed)?,
        ));
    }
    Ok(result)
}

/**
 * Plan a closed sequence with the standard jerk-limited law and look-ahead.
 */
pub(crate) fn plan(
    blocks: &[MotionBlock],
    limits: &AxisKinematicLimits,
) -> Result<MotionPlan, PlanningError> {
    MotionPlanner::new().plan_sequence(blocks, limits, &SCurveMotionLaw, &ForwardBackwardLookAhead)
}

/**
 * Return the duration of a symmetric, zero-end-acceleration jerk transition.
 *
 * The transition is triangular when `delta_velocity <= acceleration² / jerk`;
 * otherwise it has a constant-acceleration hold between its jerk ramps.
 */
pub(crate) fn transition_time(
    delta_velocity: Scalar,
    acceleration: Scalar,
    jerk: Scalar,
) -> Scalar {
    let jerk_time = acceleration / jerk;
    if delta_velocity <= acceleration * acceleration / jerk {
        2.0 * (delta_velocity / jerk).sqrt()
    } else {
        2.0 * jerk_time + delta_velocity / acceleration - jerk_time
    }
}

/**
 * Compute transition distance from its average endpoint speed and duration.
 */
pub(crate) fn transition_distance(
    entry: Scalar,
    exit: Scalar,
    acceleration: Scalar,
    jerk: Scalar,
) -> Scalar {
    (entry + exit) * 0.5 * transition_time((exit - entry).abs(), acceleration, jerk)
}

/**
 * Return the comparison allowance for a sampled physical limit.
 */
pub(crate) fn roundoff(scale: Scalar) -> Scalar {
    64.0 * Scalar::EPSILON * scale
}
