//! Regression coverage for prepared movement derivative handling.

use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{ConstantVelocityProfile, TimedMovementPrimitive};

const HALF_SECOND: Duration = Duration::from_millis(500);
const ONE_SECOND: Duration = Duration::from_secs(1);

#[derive(Clone, Debug, PartialEq)]
struct Boundary {
    kind: u8,
    primitive_id: Option<PrimitiveId>,
    execution_time: Duration,
    position: Option<Position>,
}

#[derive(Clone, Debug, PartialEq)]
struct Execution {
    position: Position,
    midpoint_position: Position,
    boundaries: Vec<Boundary>,
    consumed: Duration,
    remaining: Duration,
    velocity: Option<Vec<Option<Scalar>>>,
}

#[derive(Clone, Debug, PartialEq)]
struct FaultRun {
    code: String,
    boundaries: Vec<Boundary>,
    consumed: Duration,
    remaining: Duration,
}

/**
 * Convert one owned event into the compact form shared by both tick APIs.
 */
fn owned_boundary(event: &ExecutionEvent) -> Boundary {
    match event {
        ExecutionEvent::PrimitiveStarted {
            primitive_id,
            execution_time,
            ..
        } => Boundary {
            kind: 0,
            primitive_id: Some(*primitive_id),
            execution_time: *execution_time,
            position: None,
        },
        ExecutionEvent::PrimitiveCompleted {
            primitive_id,
            execution_time,
            position,
        } => Boundary {
            kind: 1,
            primitive_id: Some(*primitive_id),
            execution_time: *execution_time,
            position: Some(position.clone()),
        },
        ExecutionEvent::PrimitiveFaulted {
            primitive_id,
            execution_time,
        } => Boundary {
            kind: 2,
            primitive_id: Some(*primitive_id),
            execution_time: *execution_time,
            position: None,
        },
        ExecutionEvent::ExecutionCompleted { execution_time } => Boundary {
            kind: 3,
            primitive_id: None,
            execution_time: *execution_time,
            position: None,
        },
    }
}

/**
 * Convert one borrowed prepared event and its indexed completion position.
 */
fn prepared_boundary(step: &PreparedStep<'_>, index: usize) -> Boundary {
    match step.events()[index] {
        PreparedEvent::PrimitiveStarted {
            primitive_id,
            execution_time,
        } => Boundary {
            kind: 0,
            primitive_id: Some(primitive_id),
            execution_time,
            position: None,
        },
        PreparedEvent::PrimitiveCompleted {
            primitive_id,
            execution_time,
        } => Boundary {
            kind: 1,
            primitive_id: Some(primitive_id),
            execution_time,
            position: step.completion_position(index).cloned(),
        },
        PreparedEvent::PrimitiveFaulted {
            primitive_id,
            execution_time,
        } => Boundary {
            kind: 2,
            primitive_id: Some(primitive_id),
            execution_time,
            position: None,
        },
        PreparedEvent::ExecutionCompleted { execution_time } => Boundary {
            kind: 3,
            primitive_id: None,
            execution_time,
            position: None,
        },
    }
}

/**
 * Build the extreme-scale right-angle fillet used by the regressions.
 */
fn extreme_fillet() -> Result<(AxisSpace, CircularPath), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
    let start = axes.position([-8.0e307, 0.0])?;
    let corner = axes.position([0.0, 0.0])?;
    let end = axes.position([0.0, 8.0e307])?;
    let path = CircularPath::fillet(&start, &corner, &end, 3.0e307, 5.0e307)?;
    Ok((axes, path))
}

/**
 * Execute the fillet through both tick APIs, selecting prepared velocity
 * observation while retaining the same two half-second budgets.
 */
fn run_fillet(
    axes: &AxisSpace,
    path: &CircularPath,
    prepared: bool,
    velocity: bool,
) -> Result<Execution, Box<dyn std::error::Error>> {
    let movement =
        TimedMovement::with_profile(path.clone(), ConstantVelocityProfile::new(ONE_SECOND)?)?;
    let mut executor = MotionExecutor::new(movement.start().clone())?;
    executor.enqueue(TimedMovementPrimitive::borrowed(&movement))?;
    if prepared {
        executor.prepare(ExecutionCapacities {
            events: 3,
            proposals: 1,
            retirements: 1,
            transitions: 1,
            velocity,
        })?;
    }
    executor.start()?;

    let mut boundaries = Vec::new();
    let mut consumed = Duration::ZERO;
    let mut remaining = Duration::ZERO;
    let mut final_position = axes.position([-8.0e307, 0.0])?;
    let mut midpoint_position = axes.position([-8.0e307, 0.0])?;
    let mut midpoint_velocity = None;
    for index in 0..2 {
        if prepared {
            let step = executor.tick_prepared(HALF_SECOND)?;
            assert_eq!(step.outcome(), PreparedOutcome::Complete);
            consumed += step.consumed_time();
            remaining += step.remaining_time();
            if index == 0 {
                midpoint_position.clone_from(step.commanded_position());
                midpoint_velocity = step
                    .commanded_velocity()
                    .map(|value| value.axis_velocities().to_vec());
            }
            final_position.clone_from(step.commanded_position());
            boundaries
                .extend((0..step.events().len()).map(|index| prepared_boundary(&step, index)));
        } else {
            let step = executor.tick(HALF_SECOND)?;
            consumed += step.consumed_time();
            remaining += step.remaining_time();
            if index == 0 {
                midpoint_position.clone_from(step.snapshot().commanded_position());
                midpoint_velocity = step
                    .snapshot()
                    .commanded_velocity()
                    .map(|value| value.axis_velocities().to_vec());
            }
            final_position.clone_from(step.snapshot().commanded_position());
            boundaries.extend(step.events().iter().map(owned_boundary));
        }
    }
    assert_eq!(executor.state(), ExecutionState::Completed);
    Ok(Execution {
        position: final_position,
        midpoint_position,
        boundaries,
        consumed,
        remaining,
        velocity: midpoint_velocity,
    })
}

/**
 * Preserve successful extreme-scale circular interpolation, events and
 * accounting with owned and prepared velocity observation enabled or off.
 */
#[test]
fn extreme_circular_derivatives_preserve_execution_equivalence()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, path) = extreme_fillet()?;
    for axis in 0..axes.dimension() {
        let midpoint = path.derivatives(0.5, axis)?;
        assert!(midpoint.first.is_finite());
        assert!(midpoint.second.is_finite());
        assert!(
            midpoint
                .third
                .expect("midpoint third derivative is finite")
                .is_finite()
        );
    }
    let endpoint_derivatives = path.derivatives(1.0, 1)?;
    assert!(endpoint_derivatives.first.is_finite());
    assert!(endpoint_derivatives.second.is_finite());
    assert_eq!(endpoint_derivatives.third, None);

    let movement =
        TimedMovement::with_profile(path.clone(), ConstantVelocityProfile::new(ONE_SECOND)?)?;
    let midpoint_acceleration = movement.axis_acceleration_at(HALF_SECOND)?.unwrap();
    assert!(midpoint_acceleration.iter().all(|value| value.is_finite()));

    let owned = run_fillet(&axes, &path, false, true)?;
    let prepared_with_velocity = run_fillet(&axes, &path, true, true)?;
    let prepared_without_velocity = run_fillet(&axes, &path, true, false)?;
    assert_eq!(owned, prepared_with_velocity);
    assert_eq!(owned.position, prepared_without_velocity.position);
    assert_eq!(
        owned.midpoint_position,
        prepared_without_velocity.midpoint_position
    );
    assert_eq!(owned.boundaries, prepared_without_velocity.boundaries);
    assert_eq!(owned.consumed, prepared_without_velocity.consumed);
    assert_eq!(owned.remaining, prepared_without_velocity.remaining);
    assert_eq!(owned.consumed, ONE_SECOND);
    assert_eq!(owned.remaining, Duration::ZERO);
    assert_eq!(owned.position, *movement.target());
    assert!(
        owned
            .midpoint_position
            .as_slice()
            .iter()
            .all(|value| value.is_finite())
    );
    assert!(
        owned
            .velocity
            .as_ref()
            .unwrap()
            .iter()
            .flatten()
            .all(|value| value.is_finite())
    );
    assert!(prepared_without_velocity.velocity.is_none());
    Ok(())
}

/**
 * Define a valid straight arc-length path with one genuine midpoint
 * differential failure.
 */
#[derive(Debug)]
struct FailingDerivativePath {
    axes: AxisSpace,
}

impl Path for FailingDerivativePath {
    /**
     * Return the fixed one-axis coordinate space.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.axes
    }

    /**
     * Expose analytical derivatives to timed movement sampling.
     */
    fn arc_length_path(&self) -> Option<&dyn ArcLengthPath> {
        Some(self)
    }

    /**
     * Sample a finite unit-length straight line.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        if output.len() != 1 {
            return Err(MotionError::OutputDimension {
                expected: 1,
                actual: output.len(),
            });
        }
        output[0] = progress;
        Ok(())
    }
}

impl ArcLengthPath for FailingDerivativePath {
    /**
     * Return the unit length matching this path's normalized coordinate.
     */
    fn length(&self) -> PathLength {
        PathLength::new(1.0, AxisUnit::Millimeters).unwrap()
    }

    /**
     * Fail at the requested midpoint and provide valid derivatives elsewhere.
     */
    fn derivatives(&self, progress: Scalar, axis: usize) -> Result<PathDerivatives, MotionError> {
        if axis != 0 {
            return Err(MotionError::Axis(AxisError::InvalidAxisId(axis)));
        }
        if progress == 0.5 {
            return Err(MotionError::NonFiniteCoordinate { index: axis });
        }
        Ok(PathDerivatives {
            first: 1.0,
            second: 0.0,
            third: Some(0.0),
        })
    }

    /**
     * Bound the constant first and zero higher derivatives.
     */
    fn bounds(&self, axis: usize) -> Result<DerivativeBounds, MotionError> {
        if axis != 0 {
            return Err(MotionError::Axis(AxisError::InvalidAxisId(axis)));
        }
        Ok(DerivativeBounds {
            first: 1.0,
            second: 0.0,
        })
    }
}

/**
 * Run the midpoint differential failure through owned or prepared execution.
 */
fn run_derivative_failure(
    prepared: bool,
    velocity: bool,
) -> Result<FaultRun, Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let movement = TimedMovement::with_profile(
        FailingDerivativePath { axes: axes.clone() },
        ConstantVelocityProfile::new(ONE_SECOND)?,
    )?;
    let start = movement.start().clone();
    let mut executor = MotionExecutor::new(start)?;
    executor.enqueue(TimedMovementPrimitive::borrowed(&movement))?;
    if prepared {
        executor.prepare(ExecutionCapacities {
            events: 3,
            proposals: 1,
            retirements: 1,
            transitions: 1,
            velocity,
        })?;
    }
    executor.start()?;

    let result = if prepared {
        let step = executor.tick_prepared(HALF_SECOND)?;
        let fault = step
            .fault()
            .expect("midpoint derivative failure must fault");
        FaultRun {
            code: fault.code.as_str().to_owned(),
            boundaries: (0..step.events().len())
                .map(|index| prepared_boundary(&step, index))
                .collect(),
            consumed: step.consumed_time(),
            remaining: step.remaining_time(),
        }
    } else {
        let error = executor
            .tick(HALF_SECOND)
            .expect_err("midpoint derivative must fault");
        let step = error.step().expect("fault must retain its partial step");
        let fault = error
            .fault()
            .expect("execution error must retain fault details");
        FaultRun {
            code: fault.code.as_str().to_owned(),
            boundaries: step.events().iter().map(owned_boundary).collect(),
            consumed: step.consumed_time(),
            remaining: step.remaining_time(),
        }
    };
    Ok(result)
}

/**
 * Preserve external ArcLengthPath derivative errors across velocity choices.
 */
#[test]
fn external_derivative_errors_fault_with_or_without_velocity()
-> Result<(), Box<dyn std::error::Error>> {
    let owned = run_derivative_failure(false, true)?;
    let prepared_with_velocity = run_derivative_failure(true, true)?;
    let prepared_without_velocity = run_derivative_failure(true, false)?;
    assert_eq!(owned, prepared_with_velocity);
    assert_eq!(owned, prepared_without_velocity);
    assert_eq!(owned.consumed, Duration::ZERO);
    assert_eq!(owned.remaining, HALF_SECOND);
    assert_eq!(owned.boundaries.len(), 2);
    assert_eq!(owned.boundaries[0].kind, 0);
    assert_eq!(owned.boundaries[1].kind, 2);
    Ok(())
}

/**
 * Return finite zero acceleration when a uniform affine displacement
 * overflows direct endpoint subtraction.
 */
#[test]
fn overflowing_uniform_displacement_has_zero_midpoint_acceleration()
-> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let start = axes.position([-1.2e308])?;
    let target = axes.position([1.2e308])?;
    let path = LinearPath::new(start, target)?;
    let movement =
        TimedMovement::with_profile(path, ConstantVelocityProfile::new(Duration::from_secs(2))?)?;
    assert_eq!(
        movement
            .axis_acceleration_at(Duration::from_secs(1))?
            .unwrap(),
        [0.0]
    );
    Ok(())
}
