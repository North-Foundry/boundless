use std::{
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    time::Duration,
};

use boundless_sdk::prelude::*;

const DURATION: Duration = Duration::from_secs(1);

struct ExtensionPath {
    start: Position,
    target: Position,
}

impl Path for ExtensionPath {
    /**
     * Return the axis space retained by this application path.
     */
    fn axis_space(&self) -> &AxisSpace {
        self.start.axis_space()
    }

    /**
     * Interpolate the custom path's one-dimensional coordinate.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(self.axis_space(), progress, output)?;
        output[0] = self.start.as_slice()[0]
            + (self.target.as_slice()[0] - self.start.as_slice()[0]) * progress;
        Ok(())
    }
}

struct ExtensionProfile {
    duration: Duration,
}

impl MotionProfile for ExtensionProfile {
    /**
     * Return the fixed duration selected by this profile.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Sample deterministic uniform normalized progression and derivatives.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let progress = elapsed.as_secs_f64() / self.duration.as_secs_f64();
        Ok(ProfileSample::new(
            progress,
            Some(self.duration.as_secs_f64().recip()),
            Some(0.0),
            Some(0.0),
        ))
    }

    /**
     * Declare exact uniform progression for path-velocity diagnostics.
     */
    fn has_uniform_progress(&self) -> bool {
        true
    }
}

struct ExtensionPrimitive {
    movement: TimedMovement,
    elapsed: Duration,
}

impl MotionPrimitive for ExtensionPrimitive {
    /**
     * Name this application-provided prepared movement.
     */
    fn name(&self) -> &str {
        "sdk-extension"
    }

    /**
     * Declare that this primitive uses reusable movement and proposal storage.
     */
    fn supports_prepared(&self) -> bool {
        true
    }

    /**
     * Sample the retained custom path and profile through the public SDK context.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        let remaining = self.movement.duration() - self.elapsed;
        let consumed = available_time.min(remaining);
        self.elapsed += consumed;
        context.command_movement(&self.movement, self.elapsed)?;
        if self.elapsed == self.movement.duration() {
            Ok(PrimitiveResult::completed(consumed))
        } else {
            Ok(PrimitiveResult::running(consumed))
        }
    }
}

struct ExtensionValidator {
    preparations: Arc<AtomicUsize>,
    invocations: Arc<AtomicUsize>,
}

impl MotionValidator for ExtensionValidator {
    /**
     * Check the final submitted coordinate through the ordinary extension hook.
     */
    fn validate(
        &self,
        _context: &ValidationContext<'_>,
        proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        if proposed.target_position().as_slice()[0] > 4.0 {
            return Err(ValidationError::new(MotionFault::new(
                "example.extension.limit",
                "example.validator",
                "target exceeds the example limit",
                None,
                Duration::ZERO,
                FaultDetails::new(),
            )));
        }
        Ok(())
    }

    /**
     * Retain evidence that setup runs before prepared execution.
     */
    fn prepare(&mut self) {
        self.preparations.fetch_add(1, Ordering::Relaxed);
    }

    /**
     * Validate the same target rule through the prepared public extension hook.
     */
    fn validate_prepared(
        &mut self,
        context: &ValidationContext<'_>,
        proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        self.invocations.fetch_add(1, Ordering::Relaxed);
        self.validate(context, proposed)
    }
}

struct DiagnosticPrimitive {
    target: Position,
    diagnostics: MotionDiagnostics,
}

impl MotionPrimitive for DiagnosticPrimitive {
    /**
     * Name this optional-diagnostics extension fixture.
     */
    fn name(&self) -> &str {
        "diagnostics-extension"
    }

    /**
     * Declare use of borrowed proposal and diagnostics submissions.
     */
    fn supports_prepared(&self) -> bool {
        true
    }

    /**
     * Submit borrowed state and optional diagnostics without owning new buffers.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        context.command_position_ref(&self.target)?;
        context.report_diagnostics_ref(&self.diagnostics)?;
        Ok(PrimitiveResult::running(available_time))
    }
}

/**
 * Verify external path, profile, primitive, and validator implementations compose in prepared mode.
 */
#[test]
fn prepared_external_motion_and_validator_use_public_contracts() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let start = axes.position([0.0]).unwrap();
    let target = axes.position([4.0]).unwrap();
    let movement = TimedMovement::with_profile(
        ExtensionPath {
            start: start.clone(),
            target: target.clone(),
        },
        ExtensionProfile { duration: DURATION },
    )
    .unwrap();
    let preparations = Arc::new(AtomicUsize::new(0));
    let invocations = Arc::new(AtomicUsize::new(0));
    let validator = ExtensionValidator {
        preparations: Arc::clone(&preparations),
        invocations: Arc::clone(&invocations),
    };
    let mut executor = MotionExecutor::builder()
        .initial_position(start)
        .validator(validator)
        .build()
        .unwrap();
    executor
        .enqueue(ExtensionPrimitive {
            movement,
            elapsed: Duration::ZERO,
        })
        .unwrap();
    executor
        .prepare(ExecutionCapacities {
            events: 3,
            proposals: 1,
            retirements: 1,
            transitions: 1,
            velocity: true,
        })
        .unwrap();
    assert_eq!(preparations.load(Ordering::Relaxed), 1);
    executor.start().unwrap();

    let first = executor.tick_prepared(DURATION / 2).unwrap();
    assert_eq!(first.commanded_position().as_slice(), [2.0]);
    assert_eq!(first.primitive_progress(), Some(0.5));
    assert_eq!(invocations.load(Ordering::Relaxed), 1);
}

/**
 * Verify borrowed diagnostics are observed from a custom prepared primitive.
 */
#[test]
fn prepared_extension_can_report_borrowed_diagnostics() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let start = axes.position([0.0]).unwrap();
    let target = axes.position([1.0]).unwrap();
    let mut executor = MotionExecutor::new(start).unwrap();
    executor
        .enqueue(DiagnosticPrimitive {
            target,
            diagnostics: MotionDiagnostics::new()
                .with_progress(0.25)
                .with_commanded_velocity(CommandedVelocity::new([Some(1.)], None).unwrap()),
        })
        .unwrap();
    executor
        .prepare(ExecutionCapacities {
            events: 3,
            proposals: 1,
            retirements: 1,
            transitions: 1,
            velocity: true,
        })
        .unwrap();
    executor.start().unwrap();
    let step = executor.tick_prepared(DURATION).unwrap();
    assert_eq!(step.commanded_position().as_slice(), [1.0]);
    assert_eq!(step.state(), ExecutionState::Running);
    assert_eq!(step.primitive_progress(), Some(0.25));
    assert_eq!(
        step.commanded_velocity().unwrap().axis_velocities(),
        &[Some(1.)]
    );
}

#[derive(Clone, Copy)]
enum Rejection {
    Duplicate,
    Empty,
    Diagnostics,
    Time,
    Finalize,
}

struct RejectedCommand<'a> {
    target: &'a Position,
    rejection: Rejection,
    failure: Option<PrimitiveError>,
    aborted: &'a std::cell::Cell<bool>,
}

impl MotionPrimitive for RejectedCommand<'_> {
    /**
     * Identify the deliberately invalid application callback.
     */
    fn name(&self) -> &str {
        "rejected command"
    }

    /**
     * Use the public prepared submission path to exercise its runtime checks.
     */
    fn supports_prepared(&self) -> bool {
        true
    }

    /**
     * Ignore submission errors to ensure the executor still rejects the invocation.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        budget: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        if matches!(self.rejection, Rejection::Empty) {
            let _ = context.command_positions_ref(&[]);
        }
        context.command_position_ref(self.target)?;
        match self.rejection {
            Rejection::Duplicate => {
                let _ = context.command_position_ref(self.target);
            }
            Rejection::Diagnostics => {
                let _ = context
                    .report_diagnostics_ref(&MotionDiagnostics::new().with_progress(Scalar::NAN));
            }
            Rejection::Time => return Ok(PrimitiveResult::running(Duration::ZERO)),
            _ => {}
        }
        Ok(PrimitiveResult::completed(budget))
    }

    /**
     * Observe the validated candidate and reject it before commitment.
     */
    fn finalize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        assert!(matches!(self.rejection, Rejection::Finalize));
        assert_eq!(context.commanded_position(), self.target);
        assert_eq!(context.execution_time(), DURATION);
        Err(self.failure.take().expect("prebuilt finalization error"))
    }

    /**
     * Ensure abort sees the last accepted command and logical clock.
     */
    fn abort(&mut self, context: &ExecutionContext<'_>) {
        assert_eq!(context.commanded_position().as_slice(), [0.]);
        assert_eq!(context.execution_time(), Duration::ZERO);
        assert!(!self.aborted.replace(true));
    }
}

/**
 * Refuse invalid submissions and failed finalization without exposing any candidate state.
 */
#[test]
fn rejected_prepared_callbacks_abort_against_the_previous_command() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let target = axes.position([1.]).unwrap();
    for (rejection, code) in [
        (
            Rejection::Duplicate,
            "boundless.execution.multiple_proposals",
        ),
        (Rejection::Empty, "boundless.execution.empty_proposal"),
        (
            Rejection::Diagnostics,
            "boundless.execution.invalid_diagnostics",
        ),
        (
            Rejection::Time,
            "boundless.execution.invalid_time_consumption",
        ),
        (Rejection::Finalize, "example.finalize"),
    ] {
        let aborted = std::cell::Cell::new(false);
        let mut executor = MotionExecutor::new(axes.position([0.]).unwrap()).unwrap();
        let id = executor
            .enqueue(RejectedCommand {
                target: &target,
                rejection,
                aborted: &aborted,
                failure: Some(PrimitiveError::new(
                    "example.finalize",
                    "candidate rejected",
                )),
            })
            .unwrap();
        executor
            .prepare(ExecutionCapacities {
                events: 3,
                proposals: 1,
                retirements: 1,
                transitions: 1,
                velocity: false,
            })
            .unwrap();
        executor.start().unwrap();
        let step = executor.tick_prepared(DURATION).unwrap();
        assert_eq!(step.outcome(), PreparedOutcome::Faulted);
        assert_eq!(step.fault().unwrap().code.as_str(), code);
        assert_eq!(step.fault().unwrap().primitive_id, Some(id));
        assert_eq!(step.commanded_position().as_slice(), [0.]);
        assert_eq!(step.primitive_progress(), None);
        assert_eq!(step.consumed_time(), Duration::ZERO);
        assert_eq!(step.remaining_time(), DURATION);
        assert!(matches!(
            step.events(),
            [
                PreparedEvent::PrimitiveStarted { .. },
                PreparedEvent::PrimitiveFaulted { .. }
            ]
        ));
        assert!(aborted.get());
    }
}
