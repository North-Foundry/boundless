use std::{cell::Cell, rc::Rc, time::Duration};

use boundless_sdk::prelude::*;
use boundless_standard::TimedMovementPrimitive;

/**
 * A nonlinear profile that counts every temporal sample it produces.
 */
struct CountingProfile {
    duration: Duration,
    calls: Rc<Cell<usize>>,
}

impl MotionProfile for CountingProfile {
    /**
     * Return the configured duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Count the call and evaluate quadratic normalized progression.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        self.calls.set(self.calls.get() + 1);
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let time = elapsed.as_secs_f64();
        let total = self.duration.as_secs_f64();
        let ratio = time / total;
        Ok(ProfileSample::new(
            ratio * ratio,
            Some(2.0 * ratio / total),
            Some(2.0 / (total * total)),
            Some(0.0),
        ))
    }
}

/**
 * Verify one profile evaluation produces a coherent position, progress, and
 * velocity for each standard primitive tick.
 */
#[test]
fn standard_timed_primitive_samples_the_profile_once_per_tick() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let start = axes.position([0.0]).unwrap();
    let target = axes.position([10.0]).unwrap();
    let calls = Rc::new(Cell::new(0));
    let movement = TimedMovement::with_profile(
        LinearPath::new(start.clone(), target.clone()).unwrap(),
        CountingProfile {
            duration: Duration::from_secs(2),
            calls: calls.clone(),
        },
    )
    .unwrap();
    assert_eq!(calls.get(), 2);

    let middle = movement.sample_at(Duration::from_secs(1)).unwrap();
    assert_eq!(middle.position(), &axes.position([2.5]).unwrap());
    assert_eq!(middle.progress(), 0.25);
    assert_eq!(
        middle.commanded_velocity().unwrap().axis_velocities(),
        [Some(5.0)]
    );
    let end = movement.sample_at(Duration::from_secs(2)).unwrap();
    assert_eq!(end.position(), &target);
    assert_eq!(end.progress(), 1.0);
    assert_eq!(
        end.commanded_velocity().unwrap().axis_velocities(),
        [Some(10.0)]
    );

    calls.set(0);
    let mut executor = MotionExecutor::new(start).unwrap();
    executor
        .enqueue(TimedMovementPrimitive::new(movement))
        .unwrap();
    executor.start().unwrap();
    let middle = executor.tick(Duration::from_secs(1)).unwrap();
    assert_eq!(calls.get(), 1);
    assert_eq!(
        middle.snapshot().commanded_position(),
        &axes.position([2.5]).unwrap()
    );
    assert_eq!(middle.snapshot().primitive_progress(), Some(0.25));
    assert_eq!(
        middle
            .snapshot()
            .commanded_velocity()
            .unwrap()
            .axis_velocities(),
        [Some(5.0)]
    );
    assert_eq!(middle.consumed_time(), Duration::from_secs(1));
    assert_eq!(middle.remaining_time(), Duration::ZERO);
    assert_eq!(
        middle.snapshot().primitive_elapsed_time(),
        Some(Duration::from_secs(1))
    );
    assert_eq!(middle.snapshot().state(), ExecutionState::Running);

    calls.set(0);
    let end = executor.tick(Duration::from_secs(3)).unwrap();
    assert_eq!(calls.get(), 1);
    assert_eq!(end.snapshot().commanded_position(), &target);
    assert_eq!(end.consumed_time(), Duration::from_secs(1));
    assert_eq!(end.remaining_time(), Duration::from_secs(2));
    assert_eq!(end.snapshot().state(), ExecutionState::Completed);
}

/**
 * A profile that fails only at an interior execution sample.
 */
struct InteriorFailingProfile {
    duration: Duration,
}

impl MotionProfile for InteriorFailingProfile {
    /**
     * Return the configured duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Reject one interior interval while keeping both endpoints valid.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > Duration::from_millis(500) && elapsed < self.duration {
            return Err(ProfileError::NumericalFailure {
                operation: "interior sample",
            });
        }
        let ratio = elapsed.as_secs_f64() / self.duration.as_secs_f64();
        Ok(ProfileSample::new(
            ratio,
            Some(self.duration.as_secs_f64().recip()),
            Some(0.0),
            Some(0.0),
        ))
    }
}

/**
 * Preserve structured profile failures through the primitive and executor.
 */
#[test]
fn timed_primitive_preserves_profile_sampling_errors() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let start = axes.position([0.0]).unwrap();
    let movement = TimedMovement::with_profile(
        LinearPath::new(start.clone(), axes.position([10.0]).unwrap()).unwrap(),
        InteriorFailingProfile {
            duration: Duration::from_secs(2),
        },
    )
    .unwrap();
    let mut executor = MotionExecutor::new(start.clone()).unwrap();
    executor
        .enqueue(TimedMovementPrimitive::new(movement))
        .unwrap();
    executor.start().unwrap();
    let error = executor.tick(Duration::from_secs(1)).unwrap_err();
    assert_eq!(
        error.fault().unwrap().code.as_str(),
        "boundless.motion.interpolation_failed"
    );
    assert!(matches!(
        error
            .fault()
            .unwrap()
            .cause()
            .unwrap()
            .downcast_ref::<MotionError>(),
        Some(MotionError::Profile(ProfileError::NumericalFailure {
            operation: "interior sample"
        }))
    ));
    assert_eq!(executor.snapshot().commanded_position(), &start);
    assert_eq!(executor.state(), ExecutionState::Faulted);
}
