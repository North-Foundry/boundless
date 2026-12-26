//! Exercise synchronized reactive lines through the cyclic drive worker.

use super::{INITIAL, limits, run_execution};
use crate::{
    Axis, DriveState, Execution, Limits, MotionSource, ShutdownError,
    cycle::{
        Action, MotionExecution, Sample,
        reactive::{PathStatus, ReactivePath},
    },
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath};
use std::time::Duration;

/** Machine order deliberately differs from path order and includes a held axis. */
fn geometry() -> ([Axis; 3], LinearPath, AxisKinematicLimits) {
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let space = AxisSpace::builder()
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let path = LinearPath::new(
        space.position([INITIAL[2], INITIAL[0]]).unwrap(),
        space.position([3., 13.]).unwrap(),
    )
    .unwrap();
    let limit = |v, a, j| AxisKinematicLimit::new(Some(v), Some(a), Some(a), Some(j)).unwrap();
    let limits = AxisKinematicLimits::new(space, [limit(3., 8., 40.), limit(8., 4., 16.)]).unwrap();
    (axes, path, limits)
}

/** Bind only the two independent axes on this simulated machine. */
fn line(sample: &Sample) -> ReactivePath {
    let (axes, path, limits) = geometry();
    ReactivePath::on_line(
        &axes,
        path,
        &limits,
        configuration().cycle,
        sample,
        |owned| owned.indices().eq([0, 2]),
    )
    .unwrap()
}

/** Use the same fixed period for worker and generator. */
fn configuration() -> Limits {
    Limits {
        cycle: Duration::from_millis(4),
        ..limits()
    }
}

/** Traverse the line in both directions, including holds at both endpoints. */
#[test]
fn reordered_line_reverses_at_both_endpoints_with_axis_limits() {
    let config = configuration();
    let result = run_execution(config, 5000, line, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(20.)),
            1600 => Some(Action::Start(-20.)),
            3200 => Some(Action::Start(20.)),
            4800 => Some(Action::Stop),
            _ => None,
        })
    });
    assert_eq!(result.outcome, Ok(()));
    assert!(result.reports.iter().any(|r| r.state == Execution::Stopped));

    for (tick, z, y) in [(1599, 13., 3.), (3199, 7., 11.), (4799, 13., 3.)] {
        assert_eq!(result.commands[tick][0].position, z);
        assert_eq!(result.commands[tick][2].position, y);
        assert_eq!(result.commands[tick][0].velocity, 0.);
        assert_eq!(result.commands[tick][2].velocity, 0.);
    }
    let dt = config.cycle.as_secs_f64();
    let mut previous_velocity = [0.; 3];
    let mut previous_acceleration = [0.; 3];
    let mut moved_forward = false;
    let mut moved_backward = false;
    for commands in &result.commands {
        let [z, x, y] = *commands;
        assert_eq!(x.position, INITIAL[1]);
        assert_eq!(x.velocity, 0.);
        let progress = (z.position - INITIAL[0]) / 6.;
        assert!((-1e-10..=1. + 1e-10).contains(&progress));
        assert!((y.position - (INITIAL[2] - 8. * progress)).abs() < 1e-9);
        assert!((y.velocity + 8. / 6. * z.velocity).abs() < 1e-9);
        moved_forward |= z.velocity > 0.;
        moved_backward |= z.velocity < 0.;
        for (axis, v, a, j) in [(0, 8., 4., 16.), (2, 3., 8., 40.)] {
            let velocity = commands[axis].velocity;
            let acceleration = (velocity - previous_velocity[axis]) / dt;
            let jerk = (acceleration - previous_acceleration[axis]) / dt;
            assert!(velocity.abs() <= v + 1e-8);
            assert!(acceleration.abs() <= a + 1e-7);
            assert!(jerk.abs() <= j + 1e-4);
            previous_velocity[axis] = velocity;
            previous_acceleration[axis] = acceleration;
        }
    }
    assert!(moved_forward && moved_backward);
}

/** Pause while moving, resume the same target, and stop before the endpoint. */
#[test]
fn pause_resume_and_stop_preserve_the_line() {
    let result = run_execution(configuration(), 1600, line, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(2.)),
            250 => Some(Action::Pause),
            700 => Some(Action::Resume),
            1200 => Some(Action::Stop),
            _ => None,
        })
    });
    assert_eq!(result.outcome, Ok(()));
    let paused = result
        .reports
        .iter()
        .find(|r| r.state == Execution::Paused)
        .unwrap();
    assert!(paused.sample.settled(3));
    assert_eq!(result.commands[699], paused.sample.command[..3]);
    assert!(result.commands[800][0].velocity > 0.);
    let stopped = result
        .reports
        .iter()
        .find(|r| r.state == Execution::Stopped)
        .unwrap();
    assert!(stopped.sample.settled(3));
    assert!(stopped.sample.command[0].position < 13.);
    for commands in &result.commands {
        let progress = (commands[0].position - INITIAL[0]) / 6.;
        assert!((commands[2].position - (INITIAL[2] - 8. * progress)).abs() < 1e-9);
        assert_eq!(commands[1].position, INITIAL[1]);
    }
}

/** A nonfinite live target brakes before the worker reports the fault. */
#[test]
fn invalid_live_target_brakes_and_faults() {
    let result = run_execution(configuration(), 1500, line, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(2.)),
            250 => Some(Action::Start(f64::NAN)),
            _ => None,
        })
    });
    assert_eq!(
        result.outcome,
        Err(ShutdownError::Motion("INVALID_REQUEST"))
    );
    let fault = result.reports.last().unwrap();
    assert_eq!(fault.state, Execution::Faulted);
    assert!(fault.sample.cycles > 250);
    assert!(fault.sample.settled(3));
    assert!(
        result
            .commands
            .iter()
            .any(|commands| commands[0].velocity > 0.)
    );
}

/** Seed the stationary machine in bus order. */
fn origin() -> Sample {
    let mut sample = crate::cycle::reactive::tests::machine_sample();
    for (i, position) in INITIAL.into_iter().enumerate() {
        sample.command[i].position = position;
        sample.feedback[i].position = position;
        sample.feedback[i].state = DriveState::Enabled;
    }
    sample
}

/** No implicit positioning, ambiguous mapping or missing mechanical approval. */
#[test]
fn reject_invalid_line_setup_and_changed_reference() {
    let (axes, path, limits) = geometry();
    let sample = origin();
    let period = configuration().cycle;
    let rejected =
        |axes: &[Axis], limits: &AxisKinematicLimits, period, sample: &Sample, accept| {
            ReactivePath::on_line(axes, path.clone(), limits, period, sample, |_| accept).is_err()
        };
    assert!(rejected(&axes, &limits, period, &sample, false));
    assert!(rejected(&axes, &limits, Duration::ZERO, &sample, true));
    assert!(rejected(&axes[..1], &limits, period, &sample, true));
    let mut bad = axes.clone();
    for name in ["Z", "Q", ""] {
        bad[2].id = name.into();
        assert!(rejected(&bad, &limits, period, &sample, true));
    }
    let space = AxisSpace::builder().linear("Y").build().unwrap();
    let short = AxisKinematicLimits::new(space, [limits.as_slice()[0]]).unwrap();
    assert!(rejected(&axes, &short, period, &sample, true));
    for case in 0..5 {
        let mut changed = sample.clone();
        match case {
            0 => {
                changed.command[0].position += 1e-10;
                changed.feedback[0].position = changed.command[0].position;
            }
            1 => changed.feedback[1].state = DriveState::Disabled,
            2 => changed.feedback[2].velocity = 1e-10,
            3 => changed.command[1].velocity = 1.,
            _ => changed.feedback[0].position = f64::NAN,
        }
        assert!(rejected(&axes, &limits, period, &changed, true));
        let mut source = line(&sample);
        assert!(source.validate_start(&1., &changed).is_err());
        source.apply(Action::Start(1.), &changed);
        assert_eq!(source.path_status(), PathStatus::Faulted);
    }
}

/** Simulate one completed exchange of the prepared references. */
fn tick(source: &mut ReactivePath, sample: &mut Sample) {
    let period = configuration().cycle;
    source.prepare(sample, 3, period);
    for (feedback, command) in sample.feedback.iter_mut().zip(sample.command).take(3) {
        feedback.velocity = command.velocity;
        feedback.position = command.position;
    }
    source.settle(sample, 3, period.as_secs_f64());
}

/** An outward request holds indefinitely. Only an explicit stop terminates. */
#[test]
fn classify_progress_and_require_origin_after_stop() {
    let mut sample = origin();
    let mut source = line(&sample);
    assert!(source.axis_ownership(3).unwrap().indices().eq([0, 2]));
    assert!(source.axis_ownership(2).is_err());
    assert_eq!(source.path_status(), PathStatus::Initial);
    source.apply(Action::Start(4.), &sample);
    tick(&mut source, &mut sample);
    assert_eq!(source.path_status(), PathStatus::Moving);
    for _ in 0..1600 {
        tick(&mut source, &mut sample);
    }
    assert_eq!(source.path_status(), PathStatus::Final);
    assert_eq!(source.status(), (Execution::Running, None));
    source.apply(Action::Start(-2.), &sample);
    tick(&mut source, &mut sample);
    assert_eq!(source.path_status(), PathStatus::Moving);
    for _ in 0..3000 {
        tick(&mut source, &mut sample);
    }
    assert_eq!(source.path_status(), PathStatus::Initial);
    assert_eq!(source.status(), (Execution::Running, None));
    source.apply(Action::Start(2.), &sample);
    for _ in 0..150 {
        tick(&mut source, &mut sample);
    }
    source.apply(Action::Start(0.), &sample);
    for _ in 0..250 {
        tick(&mut source, &mut sample);
    }
    assert_eq!(source.path_status(), PathStatus::Interior);
    assert_eq!(source.status(), (Execution::Running, None));
    source.apply(Action::Stop, &sample);
    tick(&mut source, &mut sample);
    assert_eq!(source.path_status(), PathStatus::Stopped);
    assert!(source.validate_start(&1., &sample).is_err());
    source.apply(Action::Start(1.), &sample);
    assert_eq!(
        source.status(),
        (Execution::Faulted, Some("UNSETTLED_REFERENCE"))
    );
}

/** A single lagging drive prevents acknowledgement of a coordinated stop. */
#[test]
fn wait_for_last_drive() {
    let run = run_execution(configuration(), 800, line, |tick, _, feedback| {
        if (251..600).contains(&tick) {
            feedback[2].position += 0.1;
        }
        Ok(match tick {
            1 => Some(Action::Start(2.)),
            250 => Some(Action::Stop),
            _ => None,
        })
    });
    assert_eq!(run.outcome, Ok(()));
    let stopped = run
        .reports
        .iter()
        .find(|r| r.state == Execution::Stopped)
        .unwrap();
    assert!(stopped.sample.cycles >= 600);
    assert!(stopped.sample.settled(3));
}

/** The process snapshot and software mailbox both drive scalar speed. */
#[test]
fn shared_velocity_inputs() {
    for hardware in [false, true] {
        let mut sample = origin();
        let mut source = line(&sample);
        let mailbox = source.connect(hardware.then_some(0));
        sample
            .inputs
            .set_numeric(0, boundless_hal::Sample::Value(2.))
            .unwrap();
        tick(&mut source, &mut sample);
        assert_eq!(source.status().0, Execution::Empty);
        source.apply(Action::Start(0.), &sample);
        let stream = mailbox.map(|m| m.open(500).unwrap());
        for target in [2., -2.] {
            if let Some(tx) = &stream {
                tx.publish(target).unwrap();
            } else {
                sample
                    .inputs
                    .set_numeric(0, boundless_hal::Sample::Value(target))
                    .unwrap();
            }
            for _ in 0..400 {
                tick(&mut source, &mut sample);
            }
            assert_eq!(sample.command[0].velocity.signum(), target.signum());
            assert_eq!(sample.command[2].velocity.signum(), -target.signum());
        }
    }
}
