//! Deterministic path-clock tests driven by explicit logical ticks.

use super::*;
use crate::ramp::Ramp;
use crossbeam_channel::bounded;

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
    let mut clock = Clock::new();
    let mut sample = Sample::default();
    clock.apply(
        Action::Start(Stream {
            points,
            terminal,
            ramp: Ramp::new(20),
        }),
        &sample,
    );
    let mut prior = 1.;
    for _ in 0..200 {
        clock.advance(&mut sample, 0.001);
        let delta = sample.command[0].velocity * 0.001;
        assert!((prior - delta).abs() < 0.051);
        prior = delta;
        sample.feedback[0].position = sample.command[0].position;
        clock.settle(&sample, 1, 0.001);
        if clock.state == Execution::Faulted {
            break;
        }
    }
    assert_eq!(clock.fault, Some("MOTION_UNDERRUN"));
    assert_eq!(clock.state, Execution::Faulted);
    assert_eq!(sample.underruns, 1);
    assert_eq!(prior, 0.);
    assert!(sample.command[0].position < 128.);
}

/**
 * Verify that moving feedback prevents a stop acknowledgement.
 */
#[test]
fn drifting_feedback_cannot_acknowledge_stop() {
    let mut clock = Clock::new();
    clock.state = Execution::Stopping;
    let mut sample = Sample::default();
    sample.feedback[0].velocity = 0.1;
    for _ in 0..2000 {
        clock.settle(&sample, 1, 0.001);
    }
    assert_eq!(clock.state, Execution::Faulted);
    assert_eq!(clock.fault, Some("SETTLE_TIMEOUT"));
}
