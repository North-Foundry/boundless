//! Feed hold, resume, controlled stop and sampled derivative tests.

use super::recording_machine::{
    Commands, DEADLINE, Machine, Observations, actual, invoke, limits, machine, start_long_program,
    wait,
};
use boundless_cnc::Error;
use boundless_primitives::VirtualBus;
use crossbeam_channel::{RecvTimeoutError, bounded};
use std::{
    sync::{Arc, atomic::Ordering},
    thread,
    time::Duration,
};

/**
 * Confirm a completed pause really holds outputs over subsequent bus exchanges.
 */
fn assert_stationary_hold(machine: &Machine) {
    assert_eq!(
        machine.cnc.registry().read("/cnc/execution").unwrap(),
        "paused"
    );
    let held = actual(&machine.cnc);
    assert!(held.iter().all(|drive| drive.velocity == 0.));
    for _ in machine.trace.try_iter() {}
    for _ in 0..8 {
        let commands = machine.trace.recv_timeout(DEADLINE).unwrap();
        for (command, drive) in commands.iter().zip(held) {
            assert_eq!(command.position, drive.position);
            assert_eq!(command.velocity, 0.);
        }
    }
}

/**
 * Repeated acknowledged holds and immediate resumes retain every operation and
 * eventually complete the entire long program without a lost producer wakeup.
 */
#[test]
fn rapid_pause_resume_finishes_the_long_program() {
    let machine = machine(VirtualBus::default(), None);
    start_long_program(&machine.cnc);
    for _ in 0..6 {
        invoke(&machine.cnc, |cnc| cnc.pause()).unwrap();
        assert_stationary_hold(&machine);
        invoke(&machine.cnc, |cnc| cnc.play()).unwrap();
    }
    wait(&machine.cnc, "completion after repeated resumes", || {
        machine.cnc.registry().read("/cnc/execution").unwrap() == "completed"
    });
    let endpoint = actual(&machine.cnc);
    assert_eq!(endpoint.map(|drive| drive.position), [64., -32.]);
    assert!(endpoint.iter().all(|drive| drive.velocity == 0.));
    assert!(machine.cnc.registry().read("/cnc/fault").unwrap().is_null());
    invoke(&machine.cnc, |cnc| cnc.shutdown());
    assert_eq!(machine.observations.dropped.load(Ordering::SeqCst), 0);
}

struct ReleaseFeedback(Arc<Observations>);

impl Drop for ReleaseFeedback {
    /**
     * Release simulated drive settling even if an assertion fails.
     */
    fn drop(&mut self) {
        self.0
            .withhold_stationary_feedback
            .store(false, Ordering::SeqCst);
    }
}

/**
 * Stop supersedes an unacknowledged pause and releases both request callers.
 * Simulated unsettled feedback prevents scheduling delays from finishing Pause
 * before Stop is admitted.
 */
#[test]
fn stop_supersedes_pause_before_the_drives_settle() {
    let machine = machine(VirtualBus::default(), None);
    start_long_program(&machine.cnc);
    machine
        .observations
        .withhold_stationary_feedback
        .store(true, Ordering::SeqCst);
    let release_feedback = ReleaseFeedback(Arc::clone(&machine.observations));
    let cnc = machine.cnc.clone();
    let (pause_sender, pause_result) = bounded(1);
    let pausing = thread::spawn(move || {
        let _ = pause_sender.send(cnc.pause());
    });
    wait(&machine.cnc, "pending pause", || {
        machine.cnc.registry().read("/cnc/execution").unwrap() == "pausing"
    });
    assert_eq!(
        machine.cnc.registry().read("/cnc/commands/stop").unwrap(),
        true
    );
    let cnc = machine.cnc.clone();
    let (stop_sender, stop_result) = bounded(1);
    let stopping = thread::spawn(move || {
        let _ = stop_sender.send(cnc.stop());
    });
    wait(&machine.cnc, "stop superseding pause", || {
        machine.cnc.registry().read("/cnc/execution").unwrap() == "stopping"
    });
    assert!(matches!(
        pause_result.recv_timeout(DEADLINE).unwrap(),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        stop_result.recv_timeout(Duration::from_millis(25)),
        Err(RecvTimeoutError::Timeout)
    ));
    drop(release_feedback);
    stop_result.recv_timeout(DEADLINE).unwrap().unwrap();
    pausing.join().unwrap();
    stopping.join().unwrap();
    assert_eq!(
        machine.cnc.registry().read("/cnc/execution").unwrap(),
        "stopped"
    );
    assert!(
        actual(&machine.cnc)
            .iter()
            .all(|drive| drive.velocity == 0.)
    );
    assert!(actual(&machine.cnc)[0].position < 64.);
    invoke(&machine.cnc, |cnc| cnc.shutdown());
}

/**
 * Check finite differences of actual commanded positions on the logical cycle
 * grid. The allowance covers floating point cancellation, not percentage limit
 * overruns; these observations make no wall-clock jitter guarantee.
 */
fn assert_derivatives(commands: &[Commands]) {
    let limits = limits();
    let seconds = limits.cycle.as_secs_f64();
    assert!(commands.len() > 20);
    for (sample, window) in commands.windows(4).enumerate() {
        for (axis, command) in window[3].iter().enumerate() {
            let positions: [f64; 4] = std::array::from_fn(|index| window[index][axis].position);
            let differences = [
                positions[1] - positions[0],
                positions[2] - positions[1],
                positions[3] - positions[2],
            ];
            let velocity = differences[2] / seconds;
            let acceleration = (differences[2] - differences[1]) / seconds.powi(2);
            let jerk = (differences[2] - 2. * differences[1] + differences[0]) / seconds.powi(3);
            let scale = positions
                .iter()
                .fold(1_f64, |scale, position| scale.max(position.abs()));
            let rounding = 64. * f64::EPSILON * scale;
            assert!(
                command.velocity.is_finite()
                    && command.velocity.abs() <= limits.velocity + rounding / seconds,
                "axis {axis}, sample {sample}: velocity setpoint {} exceeds {}",
                command.velocity,
                limits.velocity,
            );
            for (name, value, limit, order) in [
                ("velocity", velocity, limits.velocity, 1),
                ("acceleration", acceleration, limits.acceleration, 2),
                ("jerk", jerk, limits.jerk, 3),
            ] {
                assert!(
                    value.is_finite() && value.abs() <= limit + rounding / seconds.powi(order),
                    "axis {axis}, sample {sample}: {name} {value} exceeds {limit}",
                );
            }
        }
    }
}

/**
 * Hold entry, held output, resume, and controlled stop obey per-axis derivative
 * bounds on the commands delivered to the hardware abstraction.
 */
#[test]
fn hold_resume_and_stop_preserve_commanded_derivative_limits() {
    let machine = machine(VirtualBus::default(), None);
    start_long_program(&machine.cnc);
    invoke(&machine.cnc, |cnc| cnc.pause()).unwrap();
    assert_eq!(
        machine.cnc.registry().read("/cnc/execution").unwrap(),
        "paused"
    );
    invoke(&machine.cnc, |cnc| cnc.play()).unwrap();
    wait(&machine.cnc, "motion after hold", || {
        actual(&machine.cnc)[0].velocity > 10.
    });
    invoke(&machine.cnc, |cnc| cnc.stop()).unwrap();
    invoke(&machine.cnc, |cnc| cnc.shutdown());
    assert_eq!(machine.observations.dropped.load(Ordering::SeqCst), 0);
    assert_derivatives(&machine.trace.try_iter().collect::<Vec<_>>());
}

/**
 * Restart an absolute program from the settled position after resuming and stopping.
 */
#[test]
fn stopped_position_is_the_start_of_the_next_program() {
    let machine = machine(VirtualBus::default(), None);
    start_long_program(&machine.cnc);
    invoke(&machine.cnc, |cnc| cnc.pause()).unwrap();
    assert_stationary_hold(&machine);
    invoke(&machine.cnc, |cnc| cnc.play()).unwrap();
    wait(&machine.cnc, "motion after resume", || {
        actual(&machine.cnc)[0].velocity > 10.
    });
    invoke(&machine.cnc, |cnc| cnc.stop()).unwrap();
    let stopped = actual(&machine.cnc);
    assert!(stopped[0].position > 0. && stopped[1].position < 0.);
    assert!(stopped.iter().all(|drive| drive.velocity == 0.));

    let x = stopped[0].position.ceil() + 2.;
    let u = stopped[1].position.ceil() + 1.;
    let source = format!("G90 G01 F600 X{x} U{u}\nG01 U{}\n", u + 1.);
    let program = machine.cnc.compile(source).unwrap();
    machine
        .cnc
        .download_auto("user/restart.bl".into(), program)
        .unwrap();
    for _ in machine.trace.try_iter() {}
    invoke(&machine.cnc, |cnc| cnc.play()).unwrap();
    wait(&machine.cnc, "restarted program completion", || {
        machine.cnc.registry().read("/cnc/execution").unwrap() == "completed"
    });
    let endpoint = actual(&machine.cnc);
    assert_eq!(endpoint.map(|drive| drive.position), [x, u + 1.]);
    assert!(endpoint.iter().all(|drive| drive.velocity == 0.));
    assert!(machine.cnc.registry().read("/cnc/fault").unwrap().is_null());
    invoke(&machine.cnc, |cnc| cnc.shutdown());

    let mut previous = stopped;
    let seconds = limits().cycle.as_secs_f64();
    for command in machine.trace.try_iter() {
        for (axis, prior) in command.iter().zip(previous) {
            assert_eq!(axis.velocity, (axis.position - prior.position) / seconds);
        }
        if command[1].position > u + 1e-8 {
            assert!((command[0].position - x).abs() < 1e-8);
        }
        previous = command;
    }
    assert_eq!(previous, endpoint);
    assert_eq!(machine.observations.dropped.load(Ordering::SeqCst), 0);
}
