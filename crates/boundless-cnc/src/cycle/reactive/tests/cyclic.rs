//! Exercise velocity authority, timing and lifecycle through the hardware owner.

use super::{INITIAL, Reactive, limits, run_with_inputs};
use crate::{
    Error, Execution, ProcessInputs, ShutdownError,
    cycle::{Action, MotionExecution, Sample},
};
use std::time::Duration;

/**
 * Channel two changes on every exchange. The other channel is a decoy.
 */
fn image(exchange: u64) -> ProcessInputs {
    let mut image = ProcessInputs::new(exchange);
    image.numeric[0] = Some(-4.);
    image.numeric[2] = Some(match exchange {
        1..=700 => 1. + (exchange % 11) as f64 / 100.,
        701..=1400 => 0.,
        _ => -1. - (exchange % 13) as f64 / 100.,
    });
    image
}

/**
 * Each evaluation uses process data and measured axis velocity from the
 * same exchange. Compare the next bus batch with an independent tracker.
 */
#[test]
fn current_feedback_drives_the_very_next_exchange() {
    let mut evaluations = 0;
    let result = run_with_inputs(
        limits(),
        2200,
        |sample| {
            Reactive::new(1, 3, limits(), sample)
                .unwrap()
                .with_control(2, |value, context| {
                    evaluations += 1;
                    assert_eq!(context.inputs.exchange, evaluations);
                    assert_eq!(context.period, limits().cycle);
                    assert_eq!(context.state, Execution::Running);
                    Ok(2. * value - context.feedback[1].velocity * 0.1)
                })
                .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        image,
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(evaluations, 2199);
    let mut tracker = limits().online_motion(INITIAL[1]).unwrap();
    for exchange in 1..2200 {
        let value = image(exchange as u64).numeric[2].unwrap();
        let target = 2. * value - result.commands[exchange - 1][1].velocity * 0.1;
        let reference = tracker.tick(target, limits().cycle).unwrap();
        assert_eq!(result.commands[exchange][1].position, reference.position);
        assert_eq!(result.commands[exchange][1].velocity, reference.velocity);
    }
    assert!(result.commands[1][1].velocity > 0.);
    assert!(result.commands[2199][1].velocity < 0.);
}

/**
 * Freeze state and ignore process images until explicitly resumed. At the
 * first resumed tick a negative measurement must supersede the old target.
 */
#[test]
fn lifecycle_preempts_control_and_resume_samples_again() {
    let mut calls = 0;
    let run = run_with_inputs(
        limits(),
        3600,
        |sample| {
            Reactive::new(1, 3, limits(), sample)
                .unwrap()
                .with_control(2, |value, context| {
                    let n = context.inputs.exchange;
                    assert!(
                        (11..600).contains(&n)
                            || (1500..2200).contains(&n)
                            || (3100..3200).contains(&n)
                    );
                    if n == 1500 {
                        assert_eq!(calls, 589);
                    }
                    calls += 1;
                    Ok(value)
                })
                .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                11 | 3100 => Some(Action::Start(())),
                600 => Some(Action::Pause),
                1500 => Some(Action::Resume),
                2200 | 3200 => Some(Action::Stop),
                _ => None,
            })
        },
        image,
    );
    assert_eq!(run.outcome, Ok(()));
    assert_eq!(calls, 589 + 700 + 100);
    assert_eq!(run.commands[0], run.commands[10]);
    assert!(run.commands[11][1].velocity > 0.);
    assert_eq!(run.commands[1199], run.commands[1499]);
    assert!(run.commands[1500][1].velocity < 0.);
    assert!(
        run.commands[2199..3100]
            .iter()
            .all(|batch| batch[1].velocity <= 0.)
    );
    assert_eq!(run.commands[2900], run.commands[3099]);
    assert!(run.commands[3100][1].velocity < 0.);
    let mut states = run.reports.iter().map(|report| report.state);
    for expected in [
        Execution::Running,
        Execution::Pausing,
        Execution::Paused,
        Execution::Running,
        Execution::Stopping,
        Execution::Stopped,
        Execution::Running,
        Execution::Stopped,
    ] {
        assert!(states.any(|state| state == expected));
    }
}

/**
 * Reject an invalid channel, a bound input or a source already activated.
 */
#[test]
fn cyclic_authority_is_exclusive_before_start() {
    let mut sample = Sample::default();
    for feedback in &mut sample.feedback[..3] {
        feedback.state = crate::DriveState::Enabled;
    }
    let source = || Reactive::new(1, 3, limits(), &sample).unwrap();
    assert!(matches!(
        source().with_control(ProcessInputs::NUMERIC_COUNT, |value, _| Ok(value)),
        Err(Error::Configuration)
    ));
    for channel in [None, Some(0)] {
        let mut axis = source();
        let _mailbox = axis.connect(channel);
        assert!(matches!(
            axis.with_control(2, |value, _| Ok(value)),
            Err(Error::Configuration)
        ));
    }
    let mut axis = source();
    axis.apply(Action::Start(1.), &sample);
    assert!(matches!(
        axis.with_control(2, |value, _| Ok(value)),
        Err(Error::Configuration)
    ));
}

/**
 * An unrepresentable jerk increment faults the real scalar solver. Do not
 * transmit a partial result or attempt another tick with invalid dynamics.
 */
#[test]
fn cyclic_numerical_failure_ends_before_next_exchange() {
    let mut config = limits();
    config.jerk = f64::from_bits(1);
    config.cycle = Duration::from_nanos(1);
    let result = run_with_inputs(
        config,
        10,
        |sample| {
            Reactive::new(1, 3, config, sample)
                .unwrap()
                .with_control(2, |value, _| Ok(value))
                .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        image,
    );
    assert_eq!(
        result.outcome,
        Err(ShutdownError::Motion("ONLINE_MOTION_FAILURE"))
    );
    assert_eq!(result.commands.len(), 1);
    assert_eq!(result.reports.last().unwrap().state, Execution::Faulted);
}

/**
 * A corrupted axis image must never reach the law, even with a valid input.
 */
#[test]
fn failed_feedback_preempts_control() {
    let mut calls = 0;
    let result = run_with_inputs(
        limits(),
        100,
        |sample| {
            Reactive::new(1, 3, limits(), sample)
                .unwrap()
                .with_control(2, |value, _| {
                    calls += 1;
                    Ok(value)
                })
                .unwrap()
        },
        |tick, _, feedback| {
            if tick == 10 {
                feedback[1].velocity = f64::NAN;
            }
            Ok((tick == 1).then_some(Action::Start(())))
        },
        image,
    );
    assert_eq!(calls, 9);
    assert_eq!(result.commands.len(), 10);
    assert_eq!(result.reports.last().unwrap().fault, Some("DRIVE_FAULT"));
}

/**
 * Input loss during a hold is immaterial. On Resume an empty channel must
 * trigger a settled fault before a retained positive request can escape.
 */
#[test]
fn missing_resume_input_never_replays_previous_velocity() {
    let mut calls = 0;
    let result = run_with_inputs(
        limits(),
        1800,
        |sample| {
            Reactive::new(1, 3, limits(), sample)
                .unwrap()
                .with_control(2, |value, _| {
                    calls += 1;
                    Ok(value)
                })
                .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start(())),
                500 => Some(Action::Pause),
                1300 => Some(Action::Resume),
                _ => None,
            })
        },
        |n| {
            if n < 500 {
                image(n)
            } else {
                ProcessInputs::new(n)
            }
        },
    );
    assert_eq!(calls, 499);
    assert_eq!(result.outcome, Err(ShutdownError::Motion("INVALID_INPUT")));
    assert!(result.reports.iter().any(|r| r.state == Execution::Paused));
    assert_eq!(result.commands.len(), 1301);
    assert_eq!(result.commands[1299], result.commands[1300]);
    assert!(result.reports.last().unwrap().sample.settled(3));
}
