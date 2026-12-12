use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{
    ForwardBackwardLookAhead, TimedMovementPrimitive, TrapezoidalProfileGenerator,
};

const ROOT_THREE: Scalar = 1.732_050_807_568_877_2;
const ROOT_TWO: Scalar = std::f64::consts::SQRT_2;

/**
 * Define a constant-radius arc whose plane is oblique to the machine axes.
 */
#[derive(Debug)]
struct ObliqueArc {
    axes: AxisSpace,
    radius: Scalar,
    angle: Scalar,
}

impl ObliqueArc {
    /**
     * Construct an arc in the orthonormal plane spanned by oblique basis vectors.
     */
    fn new(axes: AxisSpace, radius: Scalar, angle: Scalar) -> Self {
        Self {
            axes,
            radius,
            angle,
        }
    }

    /**
     * Return the first unit direction of the arc plane in X/Y/Z coordinates.
     */
    fn tangent_start() -> [Scalar; 3] {
        [1.0 / ROOT_THREE; 3]
    }

    /**
     * Evaluate the unit tangent at the arc end in X/Y/Z coordinates.
     */
    fn tangent_end(&self) -> [Scalar; 3] {
        let direction = Self::tangent_start();
        let normal = [1.0 / ROOT_TWO, -1.0 / ROOT_TWO, 0.0];
        std::array::from_fn(|axis| {
            direction[axis] * self.angle.cos() + normal[axis] * self.angle.sin()
        })
    }

    /**
     * Return the exact endpoint of the arc in the four-axis space.
     */
    fn endpoint(&self) -> Position {
        let direction = Self::tangent_start();
        let normal = [1.0 / ROOT_TWO, -1.0 / ROOT_TWO, 0.0];
        let coordinates: [Scalar; 3] = std::array::from_fn(|axis| {
            self.radius
                * (direction[axis] * self.angle.sin() + normal[axis] * (1.0 - self.angle.cos()))
        });
        self.axes
            .position([coordinates[0], coordinates[1], coordinates[2], 7.0])
            .unwrap()
    }
}

impl Path for ObliqueArc {
    /**
     * Return the ordered machine axes used by this arc.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.axes
    }

    /**
     * Evaluate the circular position at normalized arc-length progress.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        let direction = Self::tangent_start();
        let normal = [1.0 / ROOT_TWO, -1.0 / ROOT_TWO, 0.0];
        let phase = self.angle * progress;
        for axis in 0..3 {
            output[axis] =
                self.radius * (direction[axis] * phase.sin() + normal[axis] * (1.0 - phase.cos()));
        }
        output[3] = 7.0;
        Ok(())
    }
}

impl ArcLengthPath for ObliqueArc {
    /**
     * Return the physical length of this circular arc in millimeters.
     */
    fn length(&self) -> PathLength {
        PathLength::new(self.radius * self.angle, AxisUnit::Millimeters).unwrap()
    }

    /**
     * Evaluate analytical coordinate derivatives with respect to progress.
     */
    fn derivatives(&self, progress: Scalar, axis: usize) -> Result<PathDerivatives, MotionError> {
        if axis >= self.axes.dimension() {
            return Err(MotionError::OutputDimension {
                expected: self.axes.dimension(),
                actual: axis,
            });
        }
        if axis == 3 {
            return Ok(PathDerivatives {
                first: 0.0,
                second: 0.0,
                third: Some(0.0),
            });
        }

        let direction = Self::tangent_start();
        let normal = [1.0 / ROOT_TWO, -1.0 / ROOT_TWO, 0.0];
        let phase = self.angle * progress;
        let length = self.radius * self.angle;
        Ok(PathDerivatives {
            first: length * (direction[axis] * phase.cos() + normal[axis] * phase.sin()),
            second: length
                * self.angle
                * (-direction[axis] * phase.sin() + normal[axis] * phase.cos()),
            third: Some(
                -self.angle
                    * self.angle
                    * length
                    * (direction[axis] * phase.cos() + normal[axis] * phase.sin()),
            ),
        })
    }

    /**
     * Return global absolute derivative bounds for one coordinate.
     */
    fn bounds(&self, axis: usize) -> Result<DerivativeBounds, MotionError> {
        if axis >= self.axes.dimension() {
            return Err(MotionError::OutputDimension {
                expected: self.axes.dimension(),
                actual: axis,
            });
        }
        if axis == 3 {
            return Ok(DerivativeBounds {
                first: 0.0,
                second: 0.0,
            });
        }
        let direction = Self::tangent_start();
        let normal = [1.0 / ROOT_TWO, -1.0 / ROOT_TWO, 0.0];
        let plane_scale = (direction[axis] * direction[axis] + normal[axis] * normal[axis]).sqrt();
        let length = self.radius * self.angle;
        Ok(DerivativeBounds {
            first: length * plane_scale,
            second: length * self.angle * plane_scale,
        })
    }
}

/**
 * Create XYZ motion axes plus a stationary fourth axis with a jerk limit.
 */
fn axes_and_limits() -> Result<(AxisSpace, AxisKinematicLimits), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .linear("W")
        .build()?;
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(40.0)?
                .with_acceleration(12.0)?
                .with_deceleration(8.0)?,
        )
        .axis(
            "Y",
            AxisKinematicLimit::default()
                .with_velocity(35.0)?
                .with_acceleration(10.0)?
                .with_deceleration(6.0)?,
        )
        .axis(
            "Z",
            AxisKinematicLimit::default()
                .with_velocity(30.0)?
                .with_acceleration(14.0)?
                .with_deceleration(9.0)?,
        )
        .axis("W", AxisKinematicLimit::default().with_jerk(0.25)?)
        .build()?;
    Ok((axes, limits))
}

/**
 * Bound a curved axis speed and acceleration under unequal physical limits.
 */
#[test]
fn oblique_curve_projection_respects_mixed_limits_and_stationary_axis_jerk()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = axes_and_limits()?;
    let path = ObliqueArc::new(axes, 2.0, 0.8);
    let constraints = project_nonlinear_constraints(&path, &limits)?;
    let speed = constraints.max_velocity().unwrap();
    let acceleration = constraints.max_acceleration().unwrap();
    let deceleration = constraints.max_deceleration().unwrap();

    assert!(speed.is_finite() && speed > 0.0);
    assert!(acceleration.is_finite() && acceleration > 0.0);
    assert!(deceleration.is_finite() && deceleration > 0.0);
    assert_eq!(deceleration, acceleration);
    assert_eq!(path.derivatives(0.37, 3)?.first, 0.0);
    assert_eq!(path.derivatives(0.37, 3)?.second, 0.0);

    for axis in 0..3 {
        let derivative_bound = path.bounds(axis)?;
        let physical = &limits.as_slice()[axis];
        let allowed_acceleration = physical
            .max_acceleration()
            .unwrap()
            .min(physical.max_deceleration().unwrap());
        assert!(derivative_bound.first * speed <= physical.max_velocity().unwrap());
        assert!(
            derivative_bound.second * speed * speed + derivative_bound.first * acceleration
                <= allowed_acceleration
        );
        assert!(
            derivative_bound.second * speed * speed + derivative_bound.first * deceleration
                <= allowed_acceleration
        );
    }
    assert_eq!(limits.as_slice()[3].max_jerk(), Some(0.25));
    Ok(())
}

/**
 * Build a line, oblique arc, and short tangent line for look-ahead tests.
 */
fn connected_blocks(
    axes: &AxisSpace,
    arc: ObliqueArc,
    arc_control: PathControl,
) -> Result<Vec<MotionBlock>, Box<dyn std::error::Error>> {
    let direction = ObliqueArc::tangent_start();
    let start = axes.position([
        -20.0 * direction[0],
        -20.0 * direction[1],
        -20.0 * direction[2],
        7.0,
    ])?;
    let arc_start = axes.position([0.0, 0.0, 0.0, 7.0])?;
    let endpoint = arc.endpoint();
    let tangent = arc.tangent_end();
    let short_end = axes.position([
        endpoint.as_slice()[0] + 0.1 * tangent[0],
        endpoint.as_slice()[1] + 0.1 * tangent[1],
        endpoint.as_slice()[2] + 0.1 * tangent[2],
        7.0,
    ])?;
    let feed = FeedRate::millimeters_per_second(100.0)?;
    Ok(vec![
        MotionBlock::new(LinearPath::new(start, arc_start)?, feed),
        MotionBlock::new(Geometry::from_curve(arc)?, feed).with_path_control(arc_control),
        MotionBlock::new(LinearPath::new(endpoint, short_end)?, feed),
    ])
}

/**
 * Verify curved caps propagate backward and a requested stop remains exact.
 */
#[test]
fn curved_limits_propagate_backward_and_exact_stop_is_preserved()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, limits) = axes_and_limits()?;
    let arc = ObliqueArc::new(axes.clone(), 2.0, 0.8);
    let normal_blocks = connected_blocks(&axes, arc, PathControl::ExactPath)?;
    let planner = MotionPlanner::new();
    let law = TrapezoidalProfileGenerator;
    let look_ahead = ForwardBackwardLookAhead;
    let motion = planner.plan_sequence(&normal_blocks, &limits, &law, &look_ahead)?;
    let cap = project_nonlinear_constraints(normal_blocks[1].geometry().curve().unwrap(), &limits)?
        .max_velocity()
        .unwrap();
    let physical_curve_cap = cap
        * normal_blocks[1]
            .geometry()
            .curve()
            .unwrap()
            .length()
            .value();
    let speeds = motion.boundary_velocities();

    assert_eq!(speeds.len(), 4);
    assert_eq!(speeds[0], 0.0);
    assert_eq!(speeds[3], 0.0);
    assert!((speeds[1] - physical_curve_cap).abs() <= 16.0 * Scalar::EPSILON * physical_curve_cap);
    assert!(speeds[2] > 0.0 && speeds[2] <= physical_curve_cap);

    for outgoing in motion.movements().windows(2) {
        let left = outgoing[0]
            .commanded_velocity_at(outgoing[0].duration())?
            .unwrap();
        let right = outgoing[1].commanded_velocity_at(Duration::ZERO)?.unwrap();
        for (left_axis, right_axis) in left.axis_velocities().iter().zip(right.axis_velocities()) {
            match (left_axis, right_axis) {
                (Some(left), Some(right)) if *left != 0.0 || *right != 0.0 => {
                    let error = (left - right).abs();
                    assert!(error <= 64.0 * Scalar::EPSILON * left.abs().max(right.abs()));
                }
                (Some(left), Some(right)) => assert_eq!(left, right),
                _ => panic!("the trapezoidal profile should expose endpoint velocities"),
            }
        }
    }

    for (movement_index, movement) in motion.movements().iter().enumerate() {
        for sample_index in 1..100 {
            let elapsed = movement.duration() * sample_index / 100;
            let sample = movement.sample_at(elapsed)?;
            if let Some(velocity) = sample.commanded_velocity() {
                for (axis, coordinate_velocity) in velocity.axis_velocities().iter().enumerate() {
                    if let Some(coordinate_velocity) = coordinate_velocity
                        && let Some(limit) = limits.as_slice()[axis].max_velocity()
                    {
                        assert!(coordinate_velocity.abs() <= limit + 1e-9);
                    }
                }
            }
            if let Some(axis_acceleration) = movement.axis_acceleration_at(elapsed)? {
                let progress_acceleration = sample.profile_sample().acceleration().unwrap();
                for (axis, value) in axis_acceleration.iter().enumerate() {
                    let configured = &limits.as_slice()[axis];
                    let allowed = if movement_index == 1 {
                        configured
                            .max_acceleration()
                            .into_iter()
                            .chain(configured.max_deceleration())
                            .fold(None, |minimum, next| {
                                Some(minimum.map_or(next, |current: Scalar| current.min(next)))
                            })
                    } else if progress_acceleration >= 0.0 {
                        configured.max_acceleration()
                    } else {
                        configured.max_deceleration()
                    };
                    if let Some(allowed) = allowed {
                        assert!(
                            value.abs() <= allowed + 1e-8,
                            "segment {movement_index}, sample {sample_index}, axis {axis}: {value} exceeds {allowed}"
                        );
                    }
                }
            }
        }
    }

    let stopped_blocks = connected_blocks(
        &axes,
        ObliqueArc::new(axes.clone(), 2.0, 0.8),
        PathControl::ExactStop,
    )?;
    let stopped = planner.plan_sequence(&stopped_blocks, &limits, &law, &look_ahead)?;
    assert_eq!(stopped.boundary_velocities()[2], 0.0);
    assert_eq!(stopped.boundary_velocities()[0], 0.0);
    assert_eq!(*stopped.boundary_velocities().last().unwrap(), 0.0);

    let shallow_arc = ObliqueArc::new(axes.clone(), 16.0, 0.1);
    let backward_blocks = connected_blocks(&axes, shallow_arc, PathControl::ExactStop)?;
    let backward = planner.plan_sequence(&backward_blocks, &limits, &law, &look_ahead)?;
    let backward_curve = backward_blocks[1].geometry().curve().unwrap();
    let backward_normalized_cap = project_nonlinear_constraints(backward_curve, &limits)?
        .max_velocity()
        .unwrap();
    let backward_physical_cap = backward_normalized_cap * backward_curve.length().value();
    let backward_speeds = backward.boundary_velocities();
    assert_eq!(backward_speeds[0], 0.0);
    assert!(backward_speeds[1] > 0.0);
    assert!(backward_speeds[1] < backward_physical_cap);
    assert_eq!(backward_speeds[2], 0.0);
    assert_eq!(*backward_speeds.last().unwrap(), 0.0);

    let expected_duration = motion
        .movements()
        .iter()
        .map(|movement| movement.duration())
        .fold(Duration::ZERO, |elapsed, duration| elapsed + duration);
    assert_eq!(motion.duration(), expected_duration);

    let initial = normal_blocks[0].geometry().endpoints().0.clone();
    let final_position = normal_blocks.last().unwrap().geometry().endpoints().1;
    let mut executor = MotionExecutor::new(initial)?;
    TimedMovementPrimitive::enqueue_plan(&mut executor, &motion)?;
    executor.start()?;
    let step = executor.tick(motion.duration())?;
    assert_eq!(step.consumed_time(), motion.duration());
    assert_eq!(step.remaining_time(), Duration::ZERO);
    assert_eq!(step.snapshot().commanded_position(), final_position);
    Ok(())
}
