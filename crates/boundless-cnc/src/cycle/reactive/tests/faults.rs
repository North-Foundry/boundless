//! Feedback settling and fault handling through the cyclic drive worker.

use super::{limits, run};
use crate::{DriveFault, DriveState, Execution, ShutdownError, cycle::Action};

/**
 * Find the first stationary exchange after the stop issued at tick 900.
 */
fn first_rest(run: &super::Run) -> usize {
    901 + run.commands[900..]
        .iter()
        .position(|commands| commands[1].velocity == 0.)
        .unwrap()
}

/**
 * A stop must wait for velocity and then position feedback on held axes too.
 */
#[test]
fn stop_waits_for_all_feedback() {
    let mut at_rest = 0;
    let result = run(limits(), 2500, move |tick, commands, feedback| {
        if tick == 1 {
            return Ok(Some(Action::Start(4.)));
        }
        if tick == 900 {
            return Ok(Some(Action::Stop));
        }
        if tick > 900 && commands[1].velocity == 0. {
            at_rest += 1;
            if at_rest <= 3 {
                feedback[1].velocity = 0.1;
            } else if at_rest <= 6 {
                feedback[2].position += 0.01;
            }
        }
        Ok(None)
    });
    assert_eq!(result.outcome, Ok(()));
    let first = first_rest(&result);
    let stopped = result
        .reports
        .iter()
        .find(|r| r.state == Execution::Stopped)
        .unwrap();
    assert_eq!(stopped.sample.cycles, (first + 6) as u64);
    assert!(stopped.sample.settled(3));
    assert!(
        result
            .reports
            .iter()
            .any(|r| r.state == Execution::Stopping)
    );
}

/**
 * Feedback that remains displaced after braking must time out after two seconds.
 */
#[test]
fn unsettled_feedback_times_out_after_braking() {
    let result = run(limits(), 4000, move |tick, commands, feedback| {
        if tick == 1 {
            return Ok(Some(Action::Start(4.)));
        }
        if tick == 900 {
            return Ok(Some(Action::Stop));
        }
        if tick > 900 && commands[1].velocity == 0. {
            feedback[0].position += 0.01;
        }
        Ok(None)
    });
    let first = first_rest(&result);
    assert_eq!(result.outcome, Err(ShutdownError::Motion("SETTLE_TIMEOUT")));
    let fault = result.reports.last().unwrap();
    assert_eq!(fault.state, Execution::Faulted);
    assert_eq!(fault.fault, Some("SETTLE_TIMEOUT"));
    let elapsed = fault.sample.cycles as usize - first;
    assert_eq!(elapsed, 1999);
}

/**
 * An invalid request during motion must brake and settle before faulting.
 */
#[test]
fn nan_request_brakes_before_faulting() {
    let result = run(limits(), 2500, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(4.)),
            900 => Some(Action::Start(f64::NAN)),
            _ => None,
        })
    });
    assert_eq!(
        result.outcome,
        Err(ShutdownError::Motion("INVALID_REQUEST"))
    );
    let fault = result.reports.last().unwrap();
    assert_eq!(fault.state, Execution::Faulted);
    assert_eq!(fault.fault, Some("INVALID_REQUEST"));
    assert!(fault.sample.cycles > 900);
    assert!(fault.sample.settled(3));
    assert!(
        result
            .reports
            .iter()
            .any(|r| r.state == Execution::Running && r.sample.command[1].velocity > 0.)
    );
}

/**
 * Failed exchanges and invalid feedback must retain the last complete valid sample.
 */
#[test]
fn drive_fault_preserves_last_valid_feedback() {
    for failure in 0..4 {
        let result = run(limits(), 1500, move |tick, _, feedback| {
            if tick == 1 {
                return Ok(Some(Action::Start(4.)));
            }
            if tick == 900 {
                feedback[0].position += 100.;
                match failure {
                    0 => return Err(DriveFault::Axis(1)),
                    1 => feedback[1].position = f64::NAN,
                    2 => feedback[2].velocity = f64::INFINITY,
                    _ => feedback[1].state = DriveState::Faulted,
                }
            }
            Ok(None)
        });
        assert_eq!(result.outcome, Err(ShutdownError::Motion("DRIVE_FAULT")));
        let fault = result.reports.last().unwrap();
        assert_eq!(fault.state, Execution::Faulted);
        assert_eq!(fault.fault, Some("DRIVE_FAULT"));
        assert_eq!(fault.sample.cycles, 900);
        for (feedback, previous) in fault.sample.feedback.iter().zip(result.commands[898]) {
            assert_eq!(feedback.position, previous.position);
            assert_eq!(feedback.velocity, previous.velocity);
            assert_eq!(feedback.state, DriveState::Enabled);
        }
    }
}

/**
 * Invalid initial requests must not reach the generator or move any axis.
 */
#[test]
fn invalid_first_request_stays_stationary() {
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let result = run(limits(), 10, move |_, _, _| Ok(Some(Action::Start(value))));
        assert_eq!(
            result.outcome,
            Err(ShutdownError::Motion("INVALID_REQUEST"))
        );
        assert_eq!(result.commands.len(), 2);
        assert_eq!(result.commands[0], result.commands[1]);
        assert!(result.reports.last().unwrap().sample.settled(3));
    }
}

/**
 * A positive finite jerk too small to produce a representable first step
 * must terminate immediately without exchanging a stale or partial command.
 */
#[test]
fn numerical_failure_disables_before_next_exchange() {
    let mut configuration = limits();
    configuration.jerk = f64::from_bits(1);
    let result = run(configuration, 10, |_, _, _| Ok(Some(Action::Start(1.))));
    assert_eq!(
        result.outcome,
        Err(ShutdownError::Motion("ONLINE_MOTION_FAILURE"))
    );
    assert_eq!(result.commands.len(), 1);
    let fault = result.reports.last().unwrap();
    assert_eq!(fault.state, Execution::Faulted);
    assert_eq!(fault.sample.sequence, 1);
    assert_eq!(fault.sample.cycles, 1);
    assert_eq!(fault.sample.command[..3], result.commands[0]);
}

/**
 * A valid bus initialization does not authorize a start after an idle drive
 * has drifted or begun moving independently.
 */
#[test]
fn drift_before_start_inhibits_motion() {
    let result = run(limits(), 10, |_, _, feedback| {
        feedback[1].position += 0.1;
        Ok(Some(Action::Start(1.)))
    });
    assert_eq!(
        result.outcome,
        Err(ShutdownError::Motion("UNSETTLED_REFERENCE"))
    );
    assert_eq!(result.commands.len(), 1);
}

/**
 * Overflow at cruising speed must disable the bus without repeating the
 * previous moving command or publishing a setpoint that was never exchanged.
 */
#[test]
fn overflow_during_motion_does_not_replay_a_moving_command() {
    let configuration = crate::Limits {
        velocity: 1e308,
        acceleration: 1e308,
        jerk: 1e308,
        ..limits()
    };
    let run = run(configuration, 4000, |tick, _, _| {
        Ok((tick == 1).then_some(Action::Start(1e308)))
    });
    assert_eq!(
        run.outcome,
        Err(ShutdownError::Motion("ONLINE_MOTION_FAILURE"))
    );
    let last = run.commands.len() - 1;
    assert!(run.commands[last][1].position.is_finite());
    assert!(run.commands[last][1].position > run.commands[last - 1][1].position);
    assert_eq!(run.commands[last][1].velocity, 1e308);
    let fault = run.reports.last().unwrap();
    assert_eq!(fault.fault, Some("ONLINE_MOTION_FAILURE"));
    assert_eq!(fault.sample.command[..3], run.commands[last]);
    assert_eq!(fault.sample.cycles, run.commands.len() as u64);
}
