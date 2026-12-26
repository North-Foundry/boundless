//! Check the exact tick of authority transfer against a free geometric tracker.

use super::{INITIAL, cyclic_geometry, geometric, geometric_mapping::stationary, run_with_inputs};
use crate::{
    Execution,
    cycle::reactive::tests::signal,
    cycle::{
        Action,
        reactive::traversal::{
            TimedTraversalConfig, TraversalOutcome, TraversalPhase, TraversalStatus,
        },
    },
};
use boundless_runtime::{OnlineMotionState, ReactiveGeometricPath};
use std::time::Duration;

/**
 * Keep programmed return distinguishable from either external direction.
 */
fn config(max_duration: Duration) -> TimedTraversalConfig {
    TimedTraversalConfig {
        channel: 0,
        max_duration,
        max_advance_velocity: 3.,
        max_retract_velocity: 1.5,
        return_velocity: 2.5,
        periodic: None,
    }
}

/**
 * Invalid configuration must fail before activation or mutation of the result.
 */
#[test]
fn validate_timed_setup() {
    let sample = stationary();
    let sentinel = TraversalStatus {
        elapsed: Duration::from_secs(3),
        ..Default::default()
    };
    let mut status = sentinel;
    let base = config(Duration::MAX);
    let mut reject = |settings| {
        assert!(
            geometric::source(&sample)
                .with_timed_traversal(settings, &mut status)
                .is_err()
        )
    };
    reject(config(Duration::ZERO));
    reject(TimedTraversalConfig {
        channel: usize::MAX,
        ..base
    });
    reject(TimedTraversalConfig {
        return_velocity: 0.,
        ..base
    });
    for value in [-1., f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        reject(TimedTraversalConfig {
            max_advance_velocity: value,
            ..base
        });
        reject(TimedTraversalConfig {
            max_retract_velocity: value,
            ..base
        });
        reject(TimedTraversalConfig {
            return_velocity: value,
            ..base
        });
    }
    for channel in [None, Some(0)] {
        let mut path = geometric::source(&sample);
        let _mailbox = path.connect(channel);
        assert!(path.with_timed_traversal(base, &mut status).is_err());
    }
    assert_eq!(status, sentinel);
    let source = geometric::source(&sample)
        .with_timed_traversal(
            TimedTraversalConfig {
                max_advance_velocity: 0.,
                max_retract_velocity: 0.,
                ..base
            },
            &mut status,
        )
        .unwrap();
    assert_eq!(source.traversal_status(), TraversalStatus::default());
}

/**
 * Compare every transmitted command, including braking past the timeout,
 * the final reference and the terminal hold after a repeated Start.
 */
fn check(
    limit: Duration,
    last: usize,
    outcome: TraversalOutcome,
    demand: fn(usize) -> f64,
) -> OnlineMotionState {
    let mut status = TraversalStatus::default();
    let limits = geometric::configuration();
    let period = limits.cycle;
    let result = run_with_inputs(
        limits,
        5000,
        |sample| {
            geometric::source(sample)
                .with_timed_traversal(config(limit), &mut status)
                .unwrap()
        },
        |tick, _, _| Ok(matches!(tick, 1 | 4900).then_some(Action::Start(()))),
        move |tick| signal(tick, demand(tick as usize)),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(
        status,
        TraversalStatus {
            phase: TraversalPhase::Completed,
            outcome: Some(outcome),
            elapsed: period * last as u32,
            ..Default::default()
        }
    );
    let (elements, bounds) = geometric::geometry();
    let mut tracker = ReactiveGeometricPath::new(elements, &bounds).unwrap();
    let mut transition = None;
    let mut home = None;
    for (tick, batch) in result.commands.iter().enumerate().skip(1) {
        let d = demand(tick);
        let target = if tick > last {
            -2.5
        } else if d < 0. {
            1.5 * d
        } else {
            3. * d
        };
        let state = tracker.tick(target, period).unwrap();
        geometric::compare(batch, tracker.axes());
        if tick == last {
            transition = Some(state);
        }
        if tick >= last && state.position == 0. && state.velocity == 0. && state.acceleration == 0.
        {
            home.get_or_insert(tick);
        }
    }
    let completed = result
        .reports
        .iter()
        .find(|r| r.state == Execution::Completed)
        .unwrap();
    assert_eq!(completed.sample.cycles as usize, home.unwrap() + 1);
    transition.unwrap()
}

/**
 * Locate protected joins and terminal samples independently of the policy.
 */
#[test]
fn timed_end_precedes_expiry_on_the_same_tick() {
    let period = geometric::configuration().cycle;
    let (elements, bounds) = geometric::geometry();
    let mut tracker = ReactiveGeometricPath::new(elements, &bounds).unwrap();
    let mut join = None;
    let end = (1..2500)
        .find(|&tick| {
            let state = tracker.tick(3., period).unwrap();
            if state.position == 3. && state.velocity == 0. {
                join.get_or_insert(tick);
            }
            state.position == tracker.length().value()
                && state.velocity == 0.
                && state.acceleration == 0.
        })
        .unwrap();
    for deadline in [end, end + 100] {
        check(
            period * deadline as u32,
            end,
            TraversalOutcome::ReachedEnd,
            |_| 1.,
        );
    }
    for tick in [join.unwrap(), end - 1] {
        check(
            period * tick as u32,
            tick,
            TraversalOutcome::TimedOut,
            |_| 1.,
        );
    }
}

/**
 * A partial final period is charged once. Zero and negative requests count
 * even if the bounded tracker is already stationary.
 */
#[test]
fn timed_expiry_during_retargeting() {
    let expire = |n: usize, demand: fn(usize) -> f64| {
        check(
            geometric::configuration().cycle * n as u32 - Duration::from_nanos(1),
            n,
            TraversalOutcome::TimedOut,
            demand,
        )
    };
    assert!(expire(50, |_| 1.).acceleration > 0.);
    let cruise = expire(200, |_| 1.);
    assert!(cruise.velocity > 0. && cruise.acceleration == 0.);
    let hold = expire(360, |n| if n <= 140 { 1. } else { 0. });
    assert!(hold.position > 0. && hold.velocity == 0. && hold.acceleration == 0.);
    let reversing = expire(420, |n| if (201..=420).contains(&n) { -1. } else { 1. });
    assert!(reversing.velocity < 0.);
    expire(1000, |n| match n {
        201..=400 | 601..=800 => -1.,
        _ => 1.,
    });
    assert_eq!(expire(50, |_| -1.).position, 0.);
}

/**
 * Identical start and end coordinates require a complete winding each way.
 */
#[test]
fn timed_circle_uses_scalar_endpoints() {
    let mut status = TraversalStatus::default();
    let period = geometric::configuration().cycle;
    let result = run_with_inputs(
        geometric::configuration(),
        6500,
        |sample| {
            cyclic_geometry::source(sample, cyclic_geometry::Geometry::Circle)
                .with_timed_traversal(config(Duration::from_secs(20)), &mut status)
                .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        |tick| signal(tick, 1.),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.outcome, Some(TraversalOutcome::ReachedEnd));
    assert_eq!(status.phase, TraversalPhase::Completed);
    let end = (status.elapsed.as_nanos() / period.as_nanos()) as usize;
    for leg in [&result.commands[..=end], &result.commands[end..]] {
        assert!(leg.iter().any(|batch| batch[1].position < -25.99));
        for (axis, position) in leg.last().unwrap().iter().zip(INITIAL) {
            assert!((axis.position - position).abs() < 1e-10);
            assert_eq!(axis.velocity, 0.);
        }
    }
    assert!(result.commands[10][2].velocity > 0.);
    assert!(result.commands[end + 10][2].velocity < 0.);
}

/**
 * A terminal command alone cannot acknowledge feedback settlement.
 */
#[test]
fn timed_completion_waits_for_feedback() {
    let mut status = TraversalStatus::default();
    let result = run_with_inputs(
        geometric::configuration(),
        20,
        |sample| {
            geometric::source(sample)
                .with_timed_traversal(config(Duration::from_nanos(1)), &mut status)
                .unwrap()
        },
        |tick, _, feedback| {
            if (2..8).contains(&tick) {
                feedback[2].position += 0.01;
            }
            Ok((tick == 1).then_some(Action::Start(())))
        },
        |tick| signal(tick, 0.),
    );
    assert_eq!(result.outcome, Ok(()));
    assert_eq!(status.elapsed, geometric::configuration().cycle);
    assert_eq!(
        result
            .reports
            .iter()
            .find(|r| r.state == Execution::Completed)
            .unwrap()
            .sample
            .cycles,
        8
    );
}

/**
 * Return the last setpoint once, then retain completion under repeated starts.
 */
#[test]
fn timed_source_emits_terminal_output() {
    use crate::{CycleContext, MotionOutput, MotionSource, cycle::MotionExecution};
    let sample = stationary();
    let mut status = TraversalStatus::default();
    let mut source = geometric::source(&sample)
        .with_timed_traversal(config(Duration::from_nanos(1)), &mut status)
        .unwrap();
    let mut inputs = super::machine_sample().inputs;
    inputs.begin(1);
    signal(1, 0.).write(&mut inputs);
    let context = CycleContext {
        period: geometric::configuration().cycle,
        feedback: &sample.feedback[..3],
        inputs: &inputs,
        state: Execution::Running,
    };
    source.apply(Action::Start(()), &sample);
    assert!(matches!(source.evaluate(context), MotionOutput::Command(_)));
    source.settle(&sample, 3, context.period.as_secs_f64());
    source.apply(Action::Start(()), &sample);
    assert_eq!(source.status(), (Execution::Completed, None));
    assert_eq!(source.evaluate(context), MotionOutput::Completed);
}
