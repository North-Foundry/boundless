//! Deterministic composition of a buffered path and an independent reactive axis.

use crate::{
    AxisOwnership, Composite, CycleContext, DriveState, Execution, Limits, MotionOutput,
    MotionSource,
    cycle::{Action, MotionExecution, Sample, path_clock::Clock, reactive::Reactive},
    machine::MAX_AXES,
    producer::Stream,
    ramp::Ramp,
};
use boundless_benchmark::measurement::allocations::{AllocationCounters, AllocationTracker};
use crossbeam_channel::bounded;
use std::time::Duration;

/**
 * Queue a complete compact path for the first machine slot without a producer thread.
 */
fn planned_stream(ownership: AxisOwnership, ticks: usize) -> Stream {
    let (sender, points) = bounded(ticks);
    let (done, terminal) = bounded(1);
    for tick in 1..=ticks {
        let mut point = [0.; MAX_AXES];
        point[0] = 10. + tick as f64 / ticks as f64;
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
 * Reverse the reactive velocity during the path and keep it running after the
 * path completes. The two slots represent directly independent mechanisms.
 */
#[test]
fn planned_path_completes_while_reactive_axis_reverses() {
    const COUNT: usize = 2;
    const PATH_TICKS: usize = 1200;
    const REVERSE_TICK: usize = 200;
    let period = Duration::from_millis(1);
    let limits = Limits {
        velocity: 4.,
        acceleration: 8.,
        jerk: 40.,
        cycle: period,
    };
    let mut sample = Sample::default();
    for (axis, position) in [10., -8.].into_iter().enumerate() {
        sample.feedback[axis].state = DriveState::Enabled;
        sample.feedback[axis].position = position;
        sample.command[axis].position = position;
    }
    let ownership = AxisOwnership::new(COUNT, &[0]).unwrap();
    let stream = planned_stream(ownership, PATH_TICKS);
    let clock = Clock::new(ownership);
    let reactive = Reactive::new(1, COUNT, limits, &sample).unwrap();
    let mut composite =
        Composite::new(clock, reactive, &sample.command[..COUNT], |_, _| true).unwrap();
    composite.first.apply(Action::Start(stream), &sample);
    composite.second.apply(Action::Start(1.), &sample);

    let tracker = AllocationTracker::start();
    let mut saw_positive = false;
    let mut saw_reversal = false;
    let mut terminal_reactive_position = 0.;
    for tick in 1..=PATH_TICKS + 300 {
        if tick == REVERSE_TICK {
            composite.second.apply(Action::Start(-1.), &sample);
        }
        let MotionOutput::Command(commands) = composite.evaluate(CycleContext {
            inputs: &crate::ProcessInputs::default(),
            period,
            feedback: &sample.feedback[..COUNT],
            state: Execution::Running,
        }) else {
            panic!("expected a command at tick {tick}");
        };
        sample.command[..COUNT].copy_from_slice(commands);
        for axis in 0..COUNT {
            sample.feedback[axis].position = sample.command[axis].position;
            sample.feedback[axis].velocity = sample.command[axis].velocity;
        }
        if tick <= PATH_TICKS {
            assert_eq!(
                sample.command[0].position,
                10. + tick as f64 / PATH_TICKS as f64
            );
            assert!(sample.command[0].velocity > 0.);
        } else {
            assert_eq!(sample.command[0].position, 11.);
            assert_eq!(sample.command[0].velocity, 0.);
        }
        saw_positive |= tick < REVERSE_TICK && sample.command[1].velocity > 0.;
        if tick < PATH_TICKS && saw_positive && sample.command[1].velocity < 0. {
            saw_reversal = true;
        }
        if tick == PATH_TICKS + 1 {
            terminal_reactive_position = sample.command[1].position;
        }
    }
    let counters = tracker.snapshot().counters;
    drop(tracker);
    assert_eq!(counters, AllocationCounters::default());
    assert!(saw_positive && saw_reversal);
    assert!(sample.command[1].position < terminal_reactive_position);
}
