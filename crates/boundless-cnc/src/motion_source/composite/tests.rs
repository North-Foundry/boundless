//! Tick-by-tick outcome and atomic publication checks.

use super::*;
use crate::{Execution, Feedback, MotionOutput::*};
use std::time::Duration;

const START: Setpoint = Setpoint {
    position: 7.,
    velocity: 0.,
};
const END: Setpoint = Setpoint {
    position: 8.,
    velocity: 0.,
};
const MOVING: Setpoint = Setpoint {
    position: 8.,
    velocity: 1.,
};
const ADVANCE: MotionOutput<'static> = Command(&[MOVING, MOVING]);

struct Child {
    axis: usize,
    output: MotionOutput<'static>,
    calls: usize,
}

impl MotionSource for Child {
    /**
     * Claim one slot in the common batch.
     */
    fn axis_ownership(&self, count: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        AxisOwnership::new(count, &[self.axis])
    }

    /**
     * Count every evaluation, including calls that return a fault.
     */
    fn evaluate(&mut self, _: CycleContext<'_>) -> MotionOutput<'_> {
        self.calls += 1;
        self.output
    }
}

/**
 * Start both sources pending at a nonzero reference.
 */
fn pair() -> Composite<Child, Child> {
    let child = |axis| Child {
        axis,
        output: Pending,
        calls: 0,
    };
    Composite::new(child(0), child(1), &[START; 2], |_, _| true).unwrap()
}

/**
 * Supply a valid machine width and a common logical tick.
 */
fn tick(pair: &mut Composite<Child, Child>) -> MotionOutput<'_> {
    pair.evaluate(CycleContext {
        inputs: &crate::ProcessInputs::default(),
        period: Duration::from_millis(1),
        feedback: &[Feedback::default(); 2],
        state: Execution::Running,
    })
}

/**
 * Pending leaves the peer free to advance. Completion freezes the terminal
 * position while the remaining child moves, waits and eventually completes.
 */
#[test]
fn pending_and_completed_children_keep_their_own_references() {
    let mut pair = pair();
    assert_eq!(tick(&mut pair), Pending);
    pair.first.output = ADVANCE;
    assert_eq!(tick(&mut pair), Command(&[MOVING, START]));
    pair.first.output = Completed;
    pair.second.output = ADVANCE;
    assert_eq!(tick(&mut pair), Command(&[END, MOVING]));
    pair.first.output = Fault("REPOLLED");
    pair.second.output = Command(&[START, END]);
    assert_eq!(tick(&mut pair), Command(&[END, END]));
    pair.second.output = Pending;
    assert_eq!(tick(&mut pair), Pending);
    pair.second.output = Completed;
    assert_eq!(tick(&mut pair), Completed);
    assert_eq!(tick(&mut pair), Completed);
    assert_eq!((pair.first.calls, pair.second.calls), (3, 6));
}

/**
 * Publish a stationary terminal reference even without a new peer command.
 */
#[test]
fn terminal_velocity_is_cleared_once_before_quiescence() {
    for peer in [Pending, Completed] {
        let mut pair = pair();
        pair.first.output = ADVANCE;
        assert_eq!(tick(&mut pair), Command(&[MOVING, START]));
        pair.first.output = Completed;
        pair.second.output = peer;
        assert_eq!(tick(&mut pair), Command(&[END, START]));
        assert_eq!(tick(&mut pair), peer);
        assert_eq!(pair.first.calls, 2);
    }
}

/**
 * A missing sample after motion requires lifecycle intervention. No partial
 * command or implicit stop can replace the last valid batch.
 */
#[test]
fn pending_after_motion_faults_the_pair() {
    const VELOCITY_ONLY: Setpoint = Setpoint {
        velocity: 1.,
        ..START
    };
    for (batch, reference) in [
        (ADVANCE, MOVING),
        (Command(&[START, END]), END),
        (Command(&[START, VELOCITY_ONLY]), VELOCITY_ONLY),
    ] {
        let mut pair = pair();
        pair.second.output = batch;
        assert_eq!(tick(&mut pair), Command(&[START, reference]));
        pair.first.output = ADVANCE;
        pair.second.output = Pending;
        assert_eq!(tick(&mut pair), Fault("PENDING_WHILE_MOVING"));
        assert_eq!(&pair.commands[..2], &[START, reference]);
        assert_eq!(tick(&mut pair), Fault("PENDING_WHILE_MOVING"));
        assert_eq!((pair.first.calls, pair.second.calls), (2, 2));
    }
}

/**
 * Evaluate both eligible sources even on a faulting tick. Propagate child
 * faults in declaration order and never continue from advanced child state.
 */
#[test]
fn faults_are_terminal_and_preempt_publication() {
    for (first, second, code) in [
        (Fault("FIRST"), ADVANCE, "FIRST"),
        (ADVANCE, Fault("SECOND"), "SECOND"),
        (Fault("FIRST"), Fault("SECOND"), "FIRST"),
        (Command(&[]), Fault("SECOND"), "SECOND"),
        (Completed, Fault("SECOND"), "SECOND"),
        (Fault("FIRST"), Pending, "FIRST"),
    ] {
        let mut pair = pair();
        pair.first.output = first;
        pair.second.output = second;
        assert_eq!(tick(&mut pair), Fault(code));
        assert_eq!(tick(&mut pair), Fault(code));
        assert_eq!((pair.first.calls, pair.second.calls), (1, 1));
        assert_eq!(&pair.commands[..2], &[START; 2]);
    }
}

/**
 * Reject malformed batches, including nonfinite data outside owned slots.
 */
#[test]
fn invalid_commands_never_commit_either_child() {
    const BAD_POSITION: Setpoint = Setpoint {
        position: f64::NAN,
        ..START
    };
    const BAD_VELOCITY: Setpoint = Setpoint {
        velocity: f64::INFINITY,
        ..START
    };
    for (batch, code) in [
        (&[START][..], "AXIS_COUNT"),
        (&[START; 3][..], "AXIS_COUNT"),
        (&[START, BAD_POSITION][..], "INVALID_SETPOINT"),
        (&[START, BAD_VELOCITY][..], "INVALID_SETPOINT"),
        (&[BAD_POSITION, START][..], "INVALID_SETPOINT"),
    ] {
        let mut pair = pair();
        pair.first.output = ADVANCE;
        pair.second.output = Command(batch);
        assert_eq!(tick(&mut pair), Fault(code));
        assert_eq!(&pair.commands[..2], &[START; 2]);
    }
}

/**
 * Invalid inputs fail before either child can advance.
 */
#[test]
fn invalid_context_prevents_evaluation() {
    for (period, width, code) in [
        (Duration::ZERO, 2, "CYCLE_PERIOD"),
        (Duration::from_millis(1), 1, "AXIS_COUNT"),
    ] {
        let mut pair = pair();
        let context = CycleContext {
            inputs: &crate::ProcessInputs::default(),
            period,
            feedback: &[Feedback::default(); 2][..width],
            state: Execution::Running,
        };
        assert_eq!(pair.evaluate(context), Fault(code));
        assert_eq!((pair.first.calls, pair.second.calls), (0, 0));
    }
}
