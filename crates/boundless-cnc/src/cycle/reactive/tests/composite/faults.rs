//! Composite fault precedence, braking and exchange failures.

use super::*;

/**
 * No activation publishes a partial batch. Declaration order resolves ties.
 */
#[test]
fn startup_preflight_and_fault_order() {
    for invalid_target in [false, true] {
        let (stream, _done) = planned_stream(100);
        let wrong = AxisOwnership::new(3, &[2]).unwrap();
        let mut stream = Some(stream);
        let run = run_execution(
            limits(),
            10,
            |_| reversed_pair(limits(), wrong),
            move |_, _, _| {
                Ok(Some(Action::Start((
                    Some(if invalid_target { f64::NAN } else { 1. }),
                    stream.take(),
                ))))
            },
        );
        let expected = if invalid_target {
            "INVALID_REQUEST"
        } else {
            "AXIS_OWNERSHIP"
        };
        assert_eq!(run.outcome, Err(ShutdownError::Motion(expected)));
        assert_eq!(run.commands.len(), 1);
        assert_eq!(terminal(&run).sample.command, stationary().command);
    }
}

/**
 * A terminal failure in the second child discards the first child's valid step.
 */
#[test]
fn numerical_failure_aborts_exchange() {
    let (stream, done) = planned_stream(100);
    done.try_send(Ok(())).unwrap();
    let composite = pair(
        Limits {
            jerk: f64::from_bits(1),
            ..limits()
        },
        stream.ownership,
    );
    let mut stream = Some(stream);
    let run = run_execution(
        limits(),
        10,
        |_| composite,
        move |_, _, _| Ok(Some(Action::Start((stream.take(), Some(1.))))),
    );
    assert_eq!(
        run.outcome,
        Err(ShutdownError::Motion("ONLINE_MOTION_FAILURE"))
    );
    assert_eq!(run.commands.len(), 1);
    assert_eq!(terminal(&run).sample.command[..3], run.commands[0]);
}

/**
 * A path underrun or a rejected velocity update must brake both mechanisms.
 */
#[test]
fn recoverable_faults_keep_both_braking_profiles() {
    for underrun in [false, true] {
        let (stream, done) = planned_stream(if underrun { 150 } else { 1000 });
        if !underrun {
            done.try_send(Ok(())).unwrap();
        }
        let composite = pair(limits(), stream.ownership);
        let mut stream = Some(stream);
        let run = run_execution(
            limits(),
            1200,
            |_| composite,
            move |tick, _, _| {
                Ok(match tick {
                    1 => Some(Action::Start((stream.take(), Some(1.5)))),
                    150 if !underrun => Some(Action::Start((None, Some(f64::NAN)))),
                    _ => None,
                })
            },
        );
        let code = if underrun {
            "MOTION_UNDERRUN"
        } else {
            "INVALID_REQUEST"
        };
        assert_eq!(run.outcome, Err(ShutdownError::Motion(code)));
        let braking = run
            .reports
            .iter()
            .find(|r| r.state == Execution::Stopping)
            .unwrap();
        assert!(braking.sample.command[0].velocity > 0.);
        assert!(braking.sample.command[0].velocity < run.commands[100][0].velocity);
        assert!(braking.sample.command[1].velocity > 0.);
        let fault = terminal(&run);
        assert_eq!(fault.state, Execution::Faulted);
        assert_eq!(fault.fault, Some(code));
        assert_eq!(fault.sample.underruns, u64::from(underrun));
        assert!(fault.sample.settled(3));
        assert!(fault.sample.cycles > braking.sample.cycles + 100);
    }
}

/**
 * Hardware failure takes priority over braking, including on an unowned slot.
 */
#[test]
fn failed_exchange_during_braking() {
    for bus_error in [false, true] {
        let (stream, done) = planned_stream(1000);
        done.try_send(Ok(())).unwrap();
        let composite = pair(limits(), stream.ownership);
        let mut stream = Some(stream);
        let run = run_execution(
            limits(),
            1000,
            |_| composite,
            move |tick, _, feedback| {
                Ok(match tick {
                    1 => Some(Action::Start((stream.take(), Some(1.5)))),
                    150 => Some(Action::Start((None, Some(f64::NAN)))),
                    153 if bus_error => return Err(DriveFault::Axis(0)),
                    153 => {
                        feedback[2].state = DriveState::Faulted;
                        None
                    }
                    _ => None,
                })
            },
        );
        assert_eq!(run.outcome, Err(ShutdownError::Motion("DRIVE_FAULT")));
        assert_eq!(run.commands.len(), 153);
        assert_eq!(terminal(&run).sample.feedback[2].state, DriveState::Enabled);
        assert_eq!(
            terminal(&run).sample.feedback[1].position,
            run.commands[151][1].position
        );
    }
}

/**
 * Refusing a replacement stream retains both buffers through controlled braking.
 */
#[test]
fn rejected_live_stream_brakes_before_reclamation() {
    let (stream, done) = planned_stream(1000);
    done.try_send(Ok(())).unwrap();
    let (extra, _done) = planned_stream(10);
    let composite = pair(limits(), stream.ownership);
    let mut start = Some(stream);
    let mut extra = Some(extra);
    let run = run_execution(
        limits(),
        1000,
        |_| composite,
        move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((start.take(), Some(1.5)))),
                150 => Some(Action::Start((extra.take(), None))),
                _ => None,
            })
        },
    );
    assert_eq!(run.outcome, Err(ShutdownError::Motion("START_REJECTED")));
    assert!(run.commands[150][0].velocity > 0.);
    assert!(run.commands[150][1].velocity > 0.);
    assert!(terminal(&run).sample.settled(3));
}

/**
 * Two latched producer failures in the same preparation use declaration order.
 */
#[test]
fn simultaneous_planner_faults_choose_first() {
    for codes in [["LEFT", "RIGHT"], ["RIGHT", "LEFT"]] {
        let (first, done_a) = path(0, 40);
        let (second, done_b) = path(1, 40);
        done_a.try_send(Err(codes[0])).unwrap();
        done_b.try_send(Err(codes[1])).unwrap();
        let first_clock = Clock::new(first.ownership);
        let second_clock = Clock::new(second.ownership);
        let mut start = Some((Some(first), Some(second)));
        let run = run_execution(
            limits(),
            10,
            |sample| {
                Composite::new(first_clock, second_clock, &sample.command[..3], |_, _| true)
                    .unwrap()
            },
            move |_, _, _| Ok(start.take().map(Action::Start)),
        );
        assert_eq!(run.outcome, Err(ShutdownError::Motion(codes[0])));
        assert_eq!(terminal(&run).sample.command, stationary().command);
    }
}

/**
 * The first child can already have prepared a valid step when the second
 * reports an underrun. Both must keep braking through the final exchange.
 */
#[test]
fn second_child_underrun_stops_first() {
    let (stream, _done) = planned_stream(150);
    let composite = reversed_pair(limits(), stream.ownership);
    let mut start = Some((Some(1.5), Some(stream)));
    let run = run_execution(
        limits(),
        1200,
        |_| composite,
        move |_, _, _| Ok(start.take().map(Action::Start)),
    );
    assert_eq!(run.outcome, Err(ShutdownError::Motion("MOTION_UNDERRUN")));
    assert_eq!(terminal(&run).sample.underruns, 1);
    let braking = run
        .reports
        .iter()
        .find(|r| r.state == Execution::Stopping)
        .unwrap();
    assert!(braking.sample.command[0].velocity > 0.);
    assert!(braking.sample.command[1].velocity > 0.);
    assert!(terminal(&run).sample.settled(3));
}
