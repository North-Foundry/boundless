use std::time::Duration;

use crate::{CycleContext, DriveState, Execution, Feedback, MotionOutput, MotionSource, Setpoint};

struct Source {
    commands: [Setpoint; 2],
    seen: Option<(Duration, Execution, [Feedback; 2])>,
    calls: usize,
}

impl MotionSource for Source {
    /**
     * Record the cycle context and return the next scripted outcome.
     */
    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_> {
        let Ok(feedback) = context.feedback.try_into() else {
            return MotionOutput::Fault("AXIS_COUNT");
        };
        self.seen = Some((context.period, context.state, feedback));
        self.calls += 1;
        match self.calls {
            1 => MotionOutput::Pending,
            2 => MotionOutput::Command(&self.commands),
            _ => MotionOutput::Completed,
        }
    }
}

/**
 * Check pending, command and completion with ordered cycle feedback.
 */
#[test]
fn evaluates_cycle_outcomes() {
    let commands = [
        Setpoint {
            position: 3.0,
            velocity: 1.0,
        },
        Setpoint {
            position: -2.0,
            velocity: -1.0,
        },
    ];
    let feedback = [
        Feedback {
            position: 2.0,
            velocity: 0.5,
            state: DriveState::Enabled,
        },
        Feedback {
            position: -1.0,
            velocity: -0.5,
            state: DriveState::Enabled,
        },
    ];
    let context = CycleContext {
        inputs: &crate::ProcessInputs::default(),
        period: Duration::from_millis(2),
        feedback: &feedback,
        state: Execution::Running,
    };
    let mut source = Source {
        commands,
        seen: None,
        calls: 0,
    };

    assert_eq!(source.evaluate(context), MotionOutput::Pending);
    assert_eq!(source.seen, Some((context.period, context.state, feedback)));
    assert_eq!(source.evaluate(context), MotionOutput::Command(&commands));
    assert_eq!(source.evaluate(context), MotionOutput::Completed);
}

/**
 * Report a source fault without producing a partial command.
 */
#[test]
fn mismatched_feedback_returns_a_fault() {
    let mut source = Source {
        commands: [Setpoint::default(); 2],
        seen: None,
        calls: 0,
    };
    let context = CycleContext {
        inputs: &crate::ProcessInputs::default(),
        period: Duration::from_millis(1),
        feedback: &[Feedback::default()],
        state: Execution::Running,
    };
    assert_eq!(source.evaluate(context), MotionOutput::Fault("AXIS_COUNT"));
}
