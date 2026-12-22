//! Coordinated lifecycle through the generic cyclic worker.

mod faults;
mod settling;
mod stress;

use super::*;
use crate::{
    AxisOwnership, Composite, Execution,
    cycle::{Sample, path_clock::Clock},
    machine::MAX_AXES,
    producer::Stream,
    ramp::Ramp,
};

/**
 * Stationary references and enabled measured drives.
 */
fn stationary() -> Sample {
    let mut sample = Sample::default();
    for (axis, position) in INITIAL.into_iter().enumerate() {
        sample.feedback[axis].state = DriveState::Enabled;
        sample.feedback[axis].position = position;
        sample.command[axis].position = position;
    }
    sample
}

/**
 * Queue one monotonic planned path on axis zero.
 */
fn planned_stream(ticks: usize) -> (Stream, Sender<Result<(), &'static str>>) {
    path(0, ticks)
}

/**
 * A compact path on one selected machine slot.
 */
fn path(axis: usize, ticks: usize) -> (Stream, Sender<Result<(), &'static str>>) {
    let ownership = AxisOwnership::new(3, &[axis]).unwrap();
    let (sender, points) = bounded(ticks);
    let (done, terminal) = bounded(1);
    for step in 1..=ticks {
        let mut point = [0.; MAX_AXES];
        point[0] = INITIAL[axis] + step as f64 / ticks as f64;
        sender.send(point).unwrap();
    }
    (
        Stream {
            ownership,
            points,
            terminal,
            ramp: Ramp::new(4),
        },
        done,
    )
}

/**
 * Build a planned/reactive pair on slots zero and one, with slot two held.
 */
fn pair(limits: Limits, ownership: AxisOwnership) -> Composite<Clock, Reactive> {
    let sample = stationary();
    let clock = Clock::new(ownership);
    let reactive = Reactive::new(1, 3, limits, &sample).unwrap();
    Composite::new(clock, reactive, &sample.command[..3], |_, _| true).unwrap()
}

/**
 * Build a pair in the opposite declaration order for startup rollback tests.
 */
fn reversed_pair(limits: Limits, ownership: AxisOwnership) -> Composite<Reactive, Clock> {
    let sample = stationary();
    let reactive = Reactive::new(1, 3, limits, &sample).unwrap();
    let clock = Clock::new(ownership);
    Composite::new(reactive, clock, &sample.command[..3], |_, _| true).unwrap()
}

/**
 * Final terminal report, including a fault code when the worker stopped early.
 */
fn terminal(run: &Run) -> &Report {
    run.reports.last().unwrap()
}

/**
 * Planned and reactive axes move together, pause, resume and stop together.
 */
#[test]
fn planned_and_reactive_pause_resume_and_stop() {
    let limits = limits();
    let (stream, done) = planned_stream(1000);
    let composite = pair(limits, stream.ownership);
    let mut stream = Some(stream);
    done.try_send(Ok(())).unwrap();
    let result = run_execution(
        limits,
        1700,
        |_| composite,
        move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((stream.take(), Some(1.5)))),
                150 => Some(Action::Pause),
                700 => Some(Action::Resume),
                1100 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(
        result
            .reports
            .iter()
            .any(|report| report.state == Execution::Pausing)
    );
    assert!(
        result
            .reports
            .iter()
            .any(|report| report.state == Execution::Paused)
    );
    assert!(
        result
            .reports
            .iter()
            .any(|report| report.state == Execution::Stopping)
    );
    assert!(
        result
            .reports
            .iter()
            .any(|report| report.state == Execution::Stopped)
    );
    let paused = result
        .reports
        .iter()
        .find(|report| report.state == Execution::Paused)
        .unwrap();
    assert_eq!(paused.sample.command[0].velocity, 0.);
    assert_eq!(paused.sample.command[1].velocity, 0.);
    assert!(result.commands[100][0].velocity > 0.);
    assert!(result.commands[100][1].velocity > 0.);
    let paused_tick = paused.sample.cycles as usize;
    assert!(paused_tick < 700);
    assert_eq!(
        result.commands[paused_tick - 1][0],
        paused.sample.command[0]
    );
    assert_eq!(
        result.commands[paused_tick - 1][1],
        paused.sample.command[1]
    );
    assert!(result.reports.iter().any(|report| {
        report.state == Execution::Pausing
            && (report.sample.command[0].velocity > 0. || report.sample.command[1].velocity > 0.)
    }));
    assert!(result.commands[900][0].velocity > 0.);
    assert!(result.commands[900][1].velocity > 0.);
    assert_eq!(result.commands.last().unwrap()[0].velocity, 0.);
    assert_eq!(result.commands.last().unwrap()[1].velocity, 0.);
    assert_eq!(result.commands.last().unwrap()[2].position, INITIAL[2]);
}

/**
 * Retargeting the reactive child while Running reverses only its axis while
 * planned interpolation continues in the same direction.
 */
#[test]
fn reactive_reversal_does_not_disturb_planned_motion() {
    let limits = limits();
    let (stream, done) = planned_stream(1000);
    let composite = pair(limits, stream.ownership);
    let mut stream = Some(stream);
    done.try_send(Ok(())).unwrap();

    let result = run_execution(
        limits,
        1200,
        |_| composite,
        move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((stream.take(), Some(1.5)))),
                200 => Some(Action::Start((None, Some(-1.5)))),
                800 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(result.commands[150][1].velocity > 0.);
    assert!(result.commands[700][1].velocity < 0.);
    assert!(result.commands[150][0].velocity > 0.);
    assert!(result.commands[700][0].velocity > 0.);
    assert!(result.commands[199][0].position < result.commands[300][0].position);
    assert!(result.commands[300][0].position < result.commands[600][0].position);
    assert_eq!(result.commands.last().unwrap()[0].velocity, 0.);
    assert_eq!(result.commands.last().unwrap()[1].velocity, 0.);
}
