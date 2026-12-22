//! Exercise velocity tracking through the cyclic drive worker.

use super::{INITIAL, limits, run};
use crate::{Execution, Limits, Setpoint, cycle::Action};
use std::time::Duration;

/**
 * Run a request schedule through the worker and compare every exchanged
 * command with an independent online motion instance. Schedule entries are
 * actions accepted after the numbered exchange; the final action is Stop.
 */
fn check_motion(
    configuration: Limits,
    requests: &[(usize, f64)],
    stop: usize,
    cycles: usize,
) -> Vec<[Setpoint; 3]> {
    let worker_requests = requests.to_vec();
    let result = run(configuration, cycles, move |exchange, _, _| {
        if exchange == stop {
            return Ok(Some(Action::Stop));
        }
        Ok(worker_requests
            .iter()
            .find(|(tick, _)| *tick == exchange)
            .map(|(_, velocity)| Action::Start(*velocity)))
    });

    assert_eq!(result.outcome, Ok(()));
    assert!(
        result
            .reports
            .iter()
            .any(|report| report.state == Execution::Stopped)
    );
    let samples = result.commands;
    assert!(samples.len() > stop);
    let mut reference = configuration.online_motion(INITIAL[1]).unwrap();
    let mut target = 0.;
    let mut previous = Setpoint {
        position: INITIAL[1],
        velocity: 0.,
    };
    let mut previous_acceleration = 0.;
    let dt = configuration.cycle.as_secs_f64();

    for (index, commands) in samples.iter().enumerate() {
        let exchange = index + 1;
        if exchange > 1 {
            // The action from the preceding exchange controls this tick.
            if exchange - 1 == stop {
                target = 0.;
            } else if let Some((_, velocity)) =
                requests.iter().find(|(tick, _)| *tick == exchange - 1)
            {
                target = *velocity;
            }
        }
        let expected = if exchange == 1 {
            reference.state()
        } else {
            reference.tick(target, configuration.cycle).unwrap()
        };
        assert_eq!(
            commands[0],
            Setpoint {
                position: INITIAL[0],
                velocity: 0.
            }
        );
        assert_eq!(
            commands[2],
            Setpoint {
                position: INITIAL[2],
                velocity: 0.
            }
        );
        let command = commands[1];
        assert!(
            (command.position - expected.position).abs() < 1e-10,
            "position at {exchange}"
        );
        assert!(
            (command.velocity - expected.velocity).abs() < 1e-10,
            "velocity at {exchange}"
        );

        if exchange > 1 {
            let acceleration = (command.velocity - previous.velocity) / dt;
            let jerk = (acceleration - previous_acceleration) / dt;
            assert!(command.velocity.abs() <= configuration.velocity + 1e-10);
            assert!(acceleration.abs() <= configuration.acceleration + 1e-8);
            assert!(jerk.abs() <= configuration.jerk + 1e-6);
            // The trapezoidal velocity integral differs from the exact
            // position integral by at most J * dt^3 / 12.
            let displacement = command.position - previous.position;
            let integral = (command.velocity + previous.velocity) * dt / 2.;
            assert!(
                (displacement - integral).abs() <= configuration.jerk * dt.powi(3) / 12. + 1e-12
            );
            previous_acceleration = acceleration;
        }
        previous = command;
    }
    assert!(previous.velocity.abs() < 1e-10);
    assert!(previous_acceleration.abs() < 1e-8);
    samples
}

/**
 * Accelerate and cruise forward, reverse, retarget on adjacent ticks, hold a
 * zero velocity target, then move again and stop.
 */
#[test]
fn tracks_reversals_and_rapid_retargets() {
    let samples = check_motion(
        limits(),
        &[
            (1, 3.),
            (900, -3.),
            (901, 2.),
            (902, -2.),
            (903, -3.),
            (2000, 0.),
            (2800, 1.5),
        ],
        3400,
        4300,
    );
    assert!((samples[849][1].velocity - 3.).abs() < 1e-10);
    assert!((samples[1998][1].velocity + 3.).abs() < 1e-10);
    assert!(samples[2798][1].velocity.abs() < 1e-10);
}

/**
 * Use a larger cycle and requests beyond the velocity cap to exercise
 * saturation, fractional phases and braking at the configured period.
 */
#[test]
fn tracks_saturated_targets_at_a_different_period() {
    let configuration = Limits {
        cycle: Duration::from_millis(4),
        ..limits()
    };
    let samples = check_motion(
        configuration,
        &[
            (1, 10.),
            (200, -10.),
            (201, 1.),
            (202, -10.),
            (400, 0.),
            (500, 2.),
        ],
        650,
        900,
    );
    assert!((samples[189][1].velocity - configuration.velocity).abs() < 1e-10);
}

/**
 * The first braking command has exactly zero velocity but nonzero
 * acceleration. It must travel through the physically unavoidable overshoot.
 */
#[test]
fn stopping_at_a_zero_crossing_waits_for_acceleration() {
    // At 1/64 s and J=32, seven reverse ramp ticks and one braking
    // tick remove exactly 62/256 units/s and leave acceleration at -3.
    let configuration = Limits {
        jerk: 32.,
        cycle: Duration::from_nanos(15_625_000),
        ..limits()
    };
    let run = run(configuration, 100, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(62. / 256.)),
            32 => Some(Action::Start(-4.)),
            39 => Some(Action::Stop),
            40 => Some(Action::Start(4.)),
            41 => Some(Action::Stop),
            _ => None,
        })
    });
    assert_eq!(run.outcome, Ok(()));
    let crossing = run.reports.iter().find(|r| r.sample.cycles == 40).unwrap();
    assert!(crossing.sample.settled(3));
    assert_eq!(crossing.state, Execution::Stopping);
    assert!(run.commands[40][1].velocity < 0.);
    let stopped = run
        .reports
        .iter()
        .find(|r| r.state == Execution::Stopped)
        .unwrap();
    assert!(stopped.sample.cycles > 41);
    assert!(stopped.sample.settled(3));
}

/**
 * A hold retains the original target. After resuming, loss of the action
 * sender requests a controlled stop on every remaining cycle.
 */
#[test]
fn pause_resume_and_disconnect_while_moving() {
    let run = run(limits(), 2400, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(-4.)),
            800 => Some(Action::Pause),
            1600 => Some(Action::Resume),
            _ => None,
        })
    });
    assert_eq!(run.outcome, Ok(()));
    let held = run
        .reports
        .iter()
        .find(|r| r.state == Execution::Paused)
        .unwrap();
    assert!(held.sample.settled(3));
    assert_eq!(run.commands[1599][1], held.sample.command[1]);
    assert_eq!(run.commands[2399][1].velocity, -4.);
    assert!(run.commands.len() > 2401);
    let mut reference = limits()
        .online_motion(run.commands[2399][1].position)
        .unwrap();
    // Establish the same steady velocity, then compare the braking ramp.
    reference.tick(-4., Duration::from_secs(1)).unwrap();
    for commands in &run.commands[2400..] {
        let expected = reference.tick(0., limits().cycle).unwrap();
        assert_eq!(commands[1].velocity, expected.velocity);
    }
    assert_eq!(run.commands.last().unwrap()[1].velocity, 0.);
}

/**
 * A later start must continue from the last stationary command even when
 * the feedback has a small offset within the settling tolerance.
 */
#[test]
fn restart_preserves_the_stationary_reference() {
    let run = run(limits(), 2200, |tick, _, feedback| {
        for drive in feedback {
            drive.position += 5e-9;
        }
        Ok(match tick {
            1 => Some(Action::Start(2.)),
            550 => Some(Action::Stop),
            1200 => Some(Action::Start(-1.)),
            1700 => Some(Action::Stop),
            _ => None,
        })
    });
    assert_eq!(run.outcome, Ok(()));
    let stopped = run
        .reports
        .iter()
        .find(|r| r.state == Execution::Stopped)
        .unwrap();
    let reference = stopped.sample.command[1].position;
    assert!(reference > INITIAL[1]);
    let first = run.commands[1200];
    assert_eq!(first[0].position, INITIAL[0]);
    assert_eq!(first[2].position, INITIAL[2]);
    let expected = reference - limits().jerk * limits().cycle.as_secs_f64().powi(3) / 6.;
    assert!((first[1].position - expected).abs() < 1e-13);
    assert!(first[1].velocity < 0.);
}
