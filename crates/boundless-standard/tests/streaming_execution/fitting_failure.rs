use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{FixedWindow, TrapezoidalProfileGenerator};

use super::fixtures::{CAPACITIES, Machine, TICK, tick, velocity};

struct RejectHalfUnitSpeed;

impl MotionProfileGenerator for RejectHalfUnitSpeed {
    /**
     * Delegate rest-to-rest fitting to the same checked boundary method.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        self.generate_between(constraints, 0.0, 0.0)
    }
}

impl MotionLaw for RejectHalfUnitSpeed {
    /**
     * Keep the standard law's conservative propagation domain.
     */
    fn propagation_limit(&self, constraints: &ProgressConstraints) -> Result<Scalar, ProfileError> {
        TrapezoidalProfileGenerator.propagation_limit(constraints)
    }

    /**
     * Keep the standard law's forward reachability.
     */
    fn reachable_exit(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
    ) -> Result<Scalar, ProfileError> {
        TrapezoidalProfileGenerator.reachable_exit(constraints, entry)
    }

    /**
     * Keep the standard law's backward reachability.
     */
    fn reachable_entry(
        &self,
        constraints: &ProgressConstraints,
        exit: Scalar,
    ) -> Result<Scalar, ProfileError> {
        TrapezoidalProfileGenerator.reachable_entry(constraints, exit)
    }

    /**
     * Reject the eight-millimeter fixture only when its profile is requested.
     */
    fn generate_between(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
        exit: Scalar,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        if constraints.max_velocity() == Some(0.5) {
            return Err(ProfileError::InfeasibleProfile {
                reason: "injected candidate fitting failure",
            });
        }
        TrapezoidalProfileGenerator.generate_between(constraints, entry, exit)
    }
}

/**
 * A candidate fitting error leaves both the active movement and queued stop executable.
 */
#[test]
fn failed_fitting_keeps_the_published_continuation_executable() {
    let machine = Machine::new(None);
    let policy = FixedWindow { blocks: 1 };
    let mut stream = machine.stream(
        machine.executor(),
        &RejectHalfUnitSpeed,
        &policy,
        4,
        CAPACITIES,
    );
    stream.push(machine.block(0.0, 10.0)).unwrap();
    stream.push(machine.block(10.0, 20.0)).unwrap();
    assert!(stream.service().unwrap());
    let first_id = stream.primitive_id(0).unwrap();
    let first_duration = stream.movement(0).unwrap().duration();
    let tail_id = stream.primitive_id(1).unwrap();
    let tail_duration = stream.movement(1).unwrap().duration();

    assert_eq!(tick(&mut stream, TICK).active_primitive(), Some(first_id));
    assert_eq!(stream.push(machine.block(20.0, 28.0)).unwrap(), 2);
    assert!(matches!(
        stream.stage(),
        Err(StreamingError::Planning(PlanningError::Profile(
            ProfileError::InfeasibleProfile {
                reason: "injected candidate fitting failure"
            },
        )))
    ));
    assert_eq!(stream.published(), 2);
    assert_eq!(stream.primitive_id(0), Some(first_id));
    assert_eq!(stream.primitive_id(1), Some(tail_id));
    assert_eq!(stream.stats().publications, 1);
    let tail = stream.movement(1).unwrap();
    assert_eq!(tail.duration(), tail_duration);
    assert_eq!(velocity(tail, tail_duration), 0.0);

    let end = first_duration + tail_duration;
    let step = tick(&mut stream, end);
    assert_eq!(step.outcome(), PreparedOutcome::Complete);
    assert_eq!(step.state(), ExecutionState::Completed);
    assert_eq!(step.execution_time(), end);
    assert_eq!(step.remaining_time(), TICK);
    assert_eq!(
        step.events(),
        [
            PreparedEvent::PrimitiveCompleted {
                primitive_id: first_id,
                execution_time: first_duration
            },
            PreparedEvent::PrimitiveStarted {
                primitive_id: tail_id,
                execution_time: first_duration
            },
            PreparedEvent::PrimitiveCompleted {
                primitive_id: tail_id,
                execution_time: end
            },
            PreparedEvent::ExecutionCompleted {
                execution_time: end
            },
        ]
    );
    assert_eq!(step.commanded_position().as_slice(), [20.0]);
    assert_eq!(stream.reclaim(), 2);
    assert!(!stream.is_complete());
    assert_eq!(stream.len(), 1);
    assert_eq!(stream.published(), 0);
    assert_eq!(stream.input_state(), StreamInput::Open);
    assert!(matches!(
        stream.tick_prepared(Duration::ZERO),
        Err(PreparationError::InvalidState(ExecutionState::Completed))
    ));
}
