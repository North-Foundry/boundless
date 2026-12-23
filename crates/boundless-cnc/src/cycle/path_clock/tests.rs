//! Deterministic path-clock tests driven by explicit logical ticks.

mod partial;

use super::*;
use crate::cycle::prepare_next;
use crate::ramp::Ramp;
use crossbeam_channel::bounded;
use std::time::Duration;

/**
 * Verify that reserve samples permit braking after a producer stall.
 */
#[test]
fn stalled_producer_brakes_from_reserve_before_faulting() {
    let (sender, points) = bounded(128);
    let (_pending, terminal) = bounded(1);
    for i in 1..=128 {
        sender.send([i as f64; MAX_AXES]).unwrap();
    }
    let mut clock = Clock::new(AxisOwnership::all(1).unwrap());
    let mut sample = Sample::default();
    let (actions_tx, actions) = bounded(1);
    actions_tx
        .send(Action::Start(Stream {
            ownership: AxisOwnership::all(1).unwrap(),
            points,
            terminal,
            ramp: Ramp::new(20),
        }))
        .unwrap();
    let mut closing = false;
    let period = Duration::from_millis(1);
    let mut braking = false;
    let mut prior = 1.;
    for tick in 0..200 {
        let accepted = prepare_next(
            &mut clock,
            &mut sample,
            &actions,
            &mut closing,
            &mut None,
            1,
            period,
        );
        assert_eq!(accepted, tick == 0);
        let delta = sample.command[0].velocity * 0.001;
        assert!((prior - delta).abs() < 0.051);
        if clock.fault == Some("MOTION_UNDERRUN") && delta > 0. && delta < prior {
            assert_eq!(clock.state, Execution::Stopping);
            braking = true;
        }
        prior = delta;
        sample.feedback[0].position = sample.command[0].position;
        clock.settle(&sample, 1, 0.001);
        if clock.state == Execution::Faulted {
            break;
        }
    }
    assert!(braking);
    assert!(!closing);
    assert_eq!(clock.fault, Some("MOTION_UNDERRUN"));
    assert_eq!(clock.state, Execution::Faulted);
    assert_eq!(sample.underruns, 1);
    assert_eq!(prior, 0.);
    assert!(sample.command[0].position < 128.);
}

/**
 * An empty initial buffer holds the measured position until the planner times out.
 */
#[test]
fn pending_startup_holds_position_until_planner_timeout() {
    let (_points_tx, points) = bounded(128);
    let (_terminal_tx, terminal) = bounded(1);
    let (actions_tx, actions) = bounded(1);
    actions_tx
        .send(Action::Start(Stream {
            ownership: AxisOwnership::all(1).unwrap(),
            points,
            terminal,
            ramp: Ramp::new(20),
        }))
        .unwrap();
    let mut clock = Clock::new(AxisOwnership::all(1).unwrap());
    let mut sample = Sample::default();
    sample.feedback[0].position = 7.;
    sample.command[0].position = 7.;
    let mut closing = false;
    let period = Duration::from_millis(1);
    for tick in 1..=5000 {
        let accepted = prepare_next(
            &mut clock,
            &mut sample,
            &actions,
            &mut closing,
            &mut None,
            1,
            period,
        );
        assert_eq!(accepted, tick == 1);
        assert_eq!(sample.command[0].position, 7.);
        assert_eq!(sample.command[0].velocity, 0.);
        if tick < 5000 {
            assert_eq!(clock.fault, None);
            assert_eq!(clock.state, Execution::Running);
        } else {
            assert_eq!(clock.state, Execution::Stopping);
        }
        clock.settle(&sample, 1, period.as_secs_f64());
    }
    assert_eq!(clock.fault, Some("PLANNER_TIMEOUT"));
    assert_eq!(clock.state, Execution::Faulted);
    assert!(!closing);
}

/**
 * Return the last command before completion and wait for an exchanged
 * stationary command and matching feedback before acknowledging it.
 */
#[test]
fn endpoint_precedes_completion_and_settling() {
    let (sender, points) = bounded(1);
    let (done, terminal) = bounded(1);
    let mut point = [0.; MAX_AXES];
    point[..2].copy_from_slice(&[2., -1.]);
    sender.send(point).unwrap();
    done.send(Ok(())).unwrap();
    let mut clock = Clock::new(AxisOwnership::all(2).unwrap());
    let mut sample = Sample::default();
    let period = Duration::from_millis(2);
    clock.apply(
        Action::Start(Stream {
            ownership: AxisOwnership::all(2).unwrap(),
            points,
            terminal,
            ramp: Ramp::new(2),
        }),
        &sample,
    );
    clock.prepare(&mut sample, 2, period);
    assert_eq!(sample.command[0].position, 2.);
    assert_eq!(sample.command[0].velocity, 1000.);
    assert_eq!(sample.command[1].position, -1.);
    assert_eq!(sample.command[1].velocity, -500.);
    clock.settle(&sample, 2, period.as_secs_f64());
    assert_eq!(clock.state, Execution::Running);
    let context = CycleContext {
        inputs: &crate::ProcessInputs::default(),
        period,
        feedback: &sample.feedback[..2],
        state: clock.state,
    };
    assert_eq!(clock.evaluate(context), MotionOutput::Completed);
    clock.prepare(&mut sample, 2, period);
    assert!(
        sample.command[..2]
            .iter()
            .all(|command| command.velocity == 0.)
    );
    clock.settle(&sample, 2, period.as_secs_f64());
    assert_eq!(clock.state, Execution::Running);
    sample.feedback[0].position = 2.;
    sample.feedback[1].position = -1.;
    clock.settle(&sample, 2, period.as_secs_f64());
    assert_eq!(clock.state, Execution::Completed);
}

/**
 * Verify that moving feedback prevents a stop acknowledgement.
 */
#[test]
fn drifting_feedback_cannot_acknowledge_stop() {
    let mut clock = Clock::new(AxisOwnership::all(1).unwrap());
    clock.state = Execution::Stopping;
    let mut sample = Sample::default();
    sample.feedback[0].velocity = 0.1;
    for _ in 0..2000 {
        clock.settle(&sample, 1, 0.001);
    }
    assert_eq!(clock.state, Execution::Faulted);
    assert_eq!(clock.fault, Some("SETTLE_TIMEOUT"));
}
