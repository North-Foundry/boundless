//! Terminal references, delayed feedback and coordinated shutdown.

use super::*;

/**
 * Both moving children receive a stop, brake and only then report Stopped.
 */
#[test]
fn coordinated_stop_waits_for_both_moving_children() {
    let limits = limits();
    let (stream, done) = planned_stream(1000);
    let composite = pair(limits, stream.ownership);
    let mut stream = Some(stream);
    done.try_send(Ok(())).unwrap();
    let result = run_execution(
        limits,
        1000,
        |_| composite,
        move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((stream.take(), Some(1.5)))),
                150 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(result.commands[140][0].velocity > 0.);
    assert!(result.commands[140][1].velocity > 0.);
    let stopped = result
        .reports
        .iter()
        .find(|report| report.state == Execution::Stopped)
        .unwrap();
    assert!(stopped.sample.cycles > 150);
    assert_eq!(stopped.sample.command[0].velocity, 0.);
    assert_eq!(stopped.sample.command[1].velocity, 0.);
    assert_eq!(result.commands.last().unwrap()[0].velocity, 0.);
    assert_eq!(result.commands.last().unwrap()[1].velocity, 0.);
    assert_eq!(result.commands.last().unwrap()[2], stationary().command[2]);
}

/**
 * A completed planned child keeps its endpoint while the reactive axis moves
 * independently and can still be stopped without restarting the clock.
 */
#[test]
fn stop_after_planned_completion_preserves_endpoint() {
    let limits = limits();
    let (stream, done) = planned_stream(120);
    let composite = pair(limits, stream.ownership);
    let mut stream = Some(stream);
    done.try_send(Ok(())).unwrap();
    let result = run_execution(
        limits,
        1700,
        |_| composite,
        move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((stream.take(), Some(1.0)))),
                300 => Some(Action::Pause),
                900 => Some(Action::Resume),
                1150 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    assert_eq!(result.outcome, Ok(()));
    assert!(result.reports.iter().any(|r| r.state == Execution::Paused));
    assert!(result.reports.iter().any(|r| r.state == Execution::Stopped));
    assert!(result.commands[1000][1].velocity > 0.);
    assert!(
        result.commands[200..]
            .iter()
            .all(|points| points[0] == result.commands[200][0])
    );
    assert_eq!(result.commands[200][0].position, INITIAL[0] + 1.);
    assert_eq!(result.commands[200][0].velocity, 0.);
    assert!(result.commands[200][1].velocity > 0.);
    assert!(result.commands[250][1].position > result.commands[200][1].position);
    assert_eq!(result.commands.last().unwrap()[0].position, INITIAL[0] + 1.);
    assert_eq!(result.commands.last().unwrap()[0].velocity, 0.);
    assert_eq!(result.commands.last().unwrap()[1].velocity, 0.);
}

/**
 * Delayed feedback on either child keeps the composite in Stopping until both
 * owned mechanisms settle. Unowned axis feedback never blocks completion.
 */
#[test]
fn delayed_feedback_on_either_child_waits_for_settling() {
    for delayed_axis in [0, 1] {
        let limits = limits();
        let (stream, done) = planned_stream(1000);
        let composite = pair(limits, stream.ownership);
        let mut stream = Some(stream);
        done.try_send(Ok(())).unwrap();
        let result = run_execution(
            limits,
            1000,
            |_| composite,
            move |tick, commands, feedback| {
                if tick > 150 {
                    feedback[2].velocity = 0.1;
                }
                if tick > 150 && tick < 600 && commands[delayed_axis].velocity == 0. {
                    feedback[delayed_axis].velocity = 0.1;
                }
                Ok(match tick {
                    1 => Some(Action::Start((stream.take(), Some(1.5)))),
                    150 => Some(Action::Stop),
                    _ => None,
                })
            },
        );
        assert_eq!(result.outcome, Ok(()), "delayed axis {delayed_axis}");
        let stopped = result
            .reports
            .iter()
            .find(|report| report.state == Execution::Stopped)
            .unwrap();
        assert!(stopped.sample.cycles == 600, "delayed axis {delayed_axis}");
        assert_eq!(result.commands.last().unwrap()[0].velocity, 0.);
        assert_eq!(result.commands.last().unwrap()[1].velocity, 0.);
        assert_eq!(result.commands.last().unwrap()[2], stationary().command[2]);
    }
}

/**
 * Braking continues after the action sender goes away.
 */
#[test]
fn disconnected_while_moving() {
    let (stream, done) = planned_stream(1000);
    done.try_send(Ok(())).unwrap();
    let composite = pair(limits(), stream.ownership);
    let mut stream = Some(stream);
    let run = run_execution(
        limits(),
        150,
        |_| composite,
        move |tick, _, _| Ok((tick == 1).then(|| Action::Start((stream.take(), Some(1.5))))),
    );
    assert_eq!(run.outcome, Ok(()));
    for axis in [0, 1] {
        assert!(run.commands[150][axis].velocity > 0.);
        assert_eq!(run.commands.last().unwrap()[axis].velocity, 0.);
    }
}

/**
 * Only the last settled endpoint completes a pair of finite executions.
 */
#[test]
fn unequal_paths_wait_for_both_endpoints() {
    for delayed in [0, 1] {
        let (first, done_a) = path(0, 40);
        let (second, done_b) = path(1, 120);
        done_a.try_send(Ok(())).unwrap();
        done_b.try_send(Ok(())).unwrap();
        let a = Clock::new(first.ownership);
        let b = Clock::new(second.ownership);
        let mut start = Some((Some(first), Some(second)));
        let run = run_execution(
            limits(),
            300,
            |sample| Composite::new(a, b, &sample.command[..3], |_, _| true).unwrap(),
            move |tick, _, feedback| {
                if (30..200).contains(&tick) {
                    feedback[delayed].position += 0.01;
                }
                Ok(start.take().map(Action::Start))
            },
        );
        assert_eq!(run.outcome, Ok(()));
        let end = run
            .reports
            .iter()
            .find(|r| r.state == Execution::Completed)
            .unwrap();
        assert_eq!(end.sample.cycles, 200);
        assert!(end.sample.settled(3));
        assert!(run.commands[60][1].velocity > 0.);
        for points in &run.commands[60..] {
            assert_eq!(points[0].position, INITIAL[0] + 1.);
            assert_eq!(points[0].velocity, 0.);
        }
        assert_eq!(end.sample.command[1].position, INITIAL[1] + 1.);
    }
}

/**
 * Feedback drift on a finished axis delays the final acknowledgement.
 */
#[test]
fn recheck_completed_axis_on_stop() {
    let (stream, done) = planned_stream(40);
    done.try_send(Ok(())).unwrap();
    let composite = pair(limits(), stream.ownership);
    let mut start = Some(stream);
    let run = run_execution(
        limits(),
        1100,
        |_| composite,
        move |tick, _, feedback| {
            if (100..900).contains(&tick) {
                feedback[0].position += 0.1;
            }
            Ok(match tick {
                1 => Some(Action::Start((start.take(), Some(1.5)))),
                150 => Some(Action::Stop),
                _ => None,
            })
        },
    );
    let stopped = run
        .reports
        .iter()
        .find(|r| r.state == Execution::Stopped)
        .unwrap();
    assert_eq!(stopped.sample.cycles, 900);
    assert!(stopped.sample.settled(3));
}
