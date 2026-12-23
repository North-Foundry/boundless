//! Partial path ownership in machine order, with compact stream samples.

use super::*;
use boundless_benchmark::measurement::allocations::{AllocationCounters, AllocationTracker};

/**
 * Seed distinct machine references, including the unowned middle axis.
 */
fn initial_sample() -> Sample {
    let mut sample = Sample::default();
    for (axis, position) in [10., 45., -8.].into_iter().enumerate() {
        sample.feedback[axis].position = position;
        sample.command[axis].position = position;
    }
    sample
}

/**
 * Queue compact samples in ascending ownership order and mark the stream complete.
 */
fn stream(ownership: AxisOwnership, count: usize) -> Stream {
    let (sender, points) = bounded(count);
    let (done, terminal) = bounded(1);
    for step in 1..=count {
        let mut point: Positions = [0.; MAX_AXES];
        point[0] = 10. + step as f64;
        if ownership.indices().count() == 2 {
            point[1] = -8. - 2. * step as f64;
        }
        sender.send(point).unwrap();
    }
    done.send(Ok(())).unwrap();
    Stream {
        ownership,
        points,
        terminal,
        ramp: Ramp::new(4),
    }
}

/**
 * Check compact coordinates, holds and resumption with a stationary unowned axis.
 */
#[test]
fn partial_path_pauses_resumes_and_stops() {
    let ownership = AxisOwnership::new(3, &[2, 0]).unwrap();
    let mut clock = Clock::new(ownership);
    let mut sample = initial_sample();
    let period = Duration::from_millis(1);
    sample.feedback[1].position -= 1.;
    let path = stream(ownership, 100);
    let tracker = AllocationTracker::start();
    clock.apply(Action::Start(path), &sample);
    for _ in 0..10 {
        clock.prepare(&mut sample, 3, period);
        assert_eq!(sample.command[1].position, 45.);
        assert_eq!(sample.command[1].velocity, 0.);
    }
    assert!(sample.command[0].position > 10.);
    assert!(sample.command[2].position < -8.);
    let coupling_error =
        (sample.command[2].position + 8.) + 2. * (sample.command[0].position - 10.);
    assert!(coupling_error.abs() < 1e-10);

    clock.apply(Action::Pause, &sample);
    for _ in 0..20 {
        clock.prepare(&mut sample, 3, period);
        for axis in [0, 2] {
            sample.feedback[axis].position = sample.command[axis].position;
        }
        clock.settle(&sample, 3, period.as_secs_f64());
        if clock.state == Execution::Paused {
            break;
        }
    }
    assert_eq!(clock.state, Execution::Paused);
    let held = sample.command;
    clock.prepare(&mut sample, 3, period);
    assert_eq!(sample.command, held);
    clock.apply(Action::Resume, &sample);
    clock.prepare(&mut sample, 3, period);
    assert!(sample.command[0].position > held[0].position);
    let counters = tracker.snapshot().counters;
    drop(tracker);
    assert_eq!(counters, AllocationCounters::default());
    clock.apply(Action::Stop, &sample);
    for _ in 0..20 {
        clock.prepare(&mut sample, 3, period);
        for axis in [0, 2] {
            sample.feedback[axis].position = sample.command[axis].position;
        }
        clock.settle(&sample, 3, period.as_secs_f64());
        if clock.state == Execution::Stopped {
            break;
        }
    }
    assert_eq!(clock.state, Execution::Stopped);
    assert_eq!(sample.command[1].position, 45.);
    assert_eq!(sample.command[1].velocity, 0.);
    assert_eq!(clock.fault, None);
}

/**
 * Completion waits for owned feedback but ignores lag on the unowned slot.
 */
#[test]
fn partial_completion_settles_only_owned_axes() {
    let ownership = AxisOwnership::new(3, &[0, 2]).unwrap();
    let mut clock = Clock::new(ownership);
    let mut sample = initial_sample();
    let period = Duration::from_millis(1);
    clock.apply(Action::Start(stream(ownership, 3)), &sample);
    for _ in 0..3 {
        clock.prepare(&mut sample, 3, period);
    }
    assert_eq!(sample.command[0].position, 13.);
    assert_eq!(sample.command[2].position, -14.);
    assert_eq!(sample.command[1].position, 45.);
    clock.prepare(&mut sample, 3, period);
    sample.feedback[0].position = 13.;
    sample.feedback[1].position = 40.;
    sample.feedback[1].velocity = 1.;
    clock.settle(&sample, 3, period.as_secs_f64());
    assert_eq!(clock.state, Execution::Running);
    sample.feedback[2].position = -14.;
    sample.feedback[2].velocity = 0.1;
    clock.settle(&sample, 3, period.as_secs_f64());
    assert_eq!(clock.state, Execution::Running);
    sample.feedback[2].velocity = 0.;
    clock.settle(&sample, 3, period.as_secs_f64());
    assert_eq!(clock.state, Execution::Completed);
    assert_eq!(clock.fault, None);
}

/**
 * Reject a stream assigned to different slots before issuing any movement.
 */
#[test]
fn mismatched_stream_ownership_faults_before_motion() {
    let ownership = AxisOwnership::new(3, &[0, 2]).unwrap();
    let other = AxisOwnership::new(3, &[0, 1]).unwrap();
    let mut clock = Clock::new(ownership);
    let mut sample = initial_sample();
    let initial = sample.command;
    clock.apply(Action::Start(stream(other, 3)), &sample);
    clock.prepare(&mut sample, 3, Duration::from_millis(1));
    assert_eq!(clock.status(), (Execution::Faulted, Some("AXIS_OWNERSHIP")));
    assert_eq!(sample.command, initial);
}

/**
 * A single coordinate maps to its own machine slot. Initial feedback drift
 * on held axes must never replace their stationary command references.
 */
#[test]
fn one_axis_preserves_references_and_rejects_wrong_feedback_width() {
    let ownership = AxisOwnership::new(3, &[2]).unwrap();
    let mut clock = Clock::new(ownership);
    assert_eq!(clock.axis_ownership(3), Ok(ownership));
    assert_eq!(
        clock.axis_ownership(2),
        Err(AxisOwnershipError::AxisCountMismatch)
    );
    let mut sample = initial_sample();
    let initial = sample.command;
    sample.feedback[0].position += 0.5;
    let period = Duration::from_millis(1);
    clock.apply(Action::Start(stream(ownership, 1)), &sample);
    assert_eq!(
        clock.evaluate(CycleContext {
            inputs: &crate::ProcessInputs::default(),
            period,
            feedback: &sample.feedback[..2],
            state: Execution::Running,
        }),
        MotionOutput::Fault("AXIS_COUNT")
    );
    clock.prepare(&mut sample, 3, period);
    assert_eq!(&sample.command[..2], &initial[..2]);
    assert_eq!(sample.command[2].position, 11.);
    assert_eq!(clock.axis_ownership(3), Ok(ownership));
    let before = sample.command;
    clock.prepare(&mut sample, 2, period);
    assert_eq!(clock.status(), (Execution::Faulted, Some("AXIS_COUNT")));
    assert_eq!(sample.command, before);
}
