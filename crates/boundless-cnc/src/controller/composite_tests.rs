//! Observe real planner lifetime across composite shutdown and starvation.

use super::*;
use crate::{Axis, AxisOwnership, Bus, Configuration, DriveFault, Feedback, Limits, Setpoint};
use boundless_sim::VirtualBus;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

#[track_caller]
fn wait_until(mut ready: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while !ready() {
        assert!(Instant::now() < deadline);
        thread::sleep(Duration::from_millis(1));
    }
}

/** Start a path much longer than the bounded producer channel. */
fn running() -> (Controller, std::sync::Weak<boundless_runtime::Program>) {
    let config = Configuration {
        id: "starvation".into(),
        axes: ["X", "Y"]
            .map(|id| Axis {
                id: id.into(),
                initial: 0.,
            })
            .into(),
        limits: Limits {
            velocity: 10.,
            acceleration: 1000.,
            jerk: 100000.,
            cycle: Duration::from_millis(1),
        },
    };
    let cnc = Controller::builder(
        config,
        VirtualBus::default(),
        crate::MotionConfig::composite(AxisOwnership::new(2, &[0]).unwrap(), 1, |a, b| {
            a.owns(0) && b.owns(1)
        }),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap();
    let program = cnc.compile("G01 X1000 F300".into()).unwrap();
    let released = Arc::downgrade(&program.program);
    cnc.download_mdi(program).unwrap();
    cnc.mode(Mode::Mdi).unwrap();
    cnc.play_with_velocity(-3.).unwrap();
    let state = cnc.registry();
    wait_until(|| velocity(&state, "X") > 0. && velocity(&state, "Y") < 0.);
    (cnc, released)
}

fn velocity(state: &Registry, axis: &str) -> f64 {
    state
        .read(&format!("/motion/axes/{axis}/velocity"))
        .unwrap()
        .as_f64()
        .unwrap()
}

/** Disconnect a running pair and verify the detached producer also exits. */
#[test]
fn shutdown_during_motion_releases_long_program() {
    let (cnc, released) = running();
    assert!(released.strong_count() >= 2);
    cnc.try_shutdown().unwrap();
    wait_until(|| released.strong_count() == 0);
}

/**
 * Stop replenishing an active stream. Both references must brake and the
 * detached planner must release its program even when its gate was held.
 */
#[test]
fn starvation_brakes_both_axes_and_releases_planner() {
    let (cnc, released) = running();
    let state = cnc.registry();
    cnc.request(Request::StallPlanner).unwrap();
    wait_until(|| state.read("/cnc/fault").unwrap() == "MOTION_UNDERRUN");
    assert_eq!(state.read("/machine/timing/underruns").unwrap(), 1);
    assert_eq!((velocity(&state, "X"), velocity(&state, "Y")), (0., 0.));
    assert_eq!(
        cnc.try_shutdown(),
        Err(ShutdownError::Motion("MOTION_UNDERRUN"))
    );
    wait_until(|| released.strong_count() == 0);
}

fn position(state: &Registry, axis: &str) -> f64 {
    state
        .read(&format!("/motion/axes/{axis}/actual"))
        .unwrap()
        .as_f64()
        .unwrap()
}

fn execution(state: &Registry, expected: &str) -> bool {
    state.read("/cnc/execution").unwrap() == expected
}

fn settled(state: &Registry) {
    for axis in ["X", "Y"] {
        assert_eq!(velocity(state, axis), 0.);
    }
}

/**
 * Let the long stream run well beyond its bounded buffer before holding it.
 * The paused clock no longer drains the producer's channel.
 */
fn hold_full_stream(cnc: &Controller, program: &std::sync::Weak<boundless_runtime::Program>) {
    let state = cnc.registry();
    wait_until(|| position(&state, "X") > 3.);
    cnc.pause().unwrap();
    assert!(execution(&state, "paused"));
    settled(&state);
    assert!(program.strong_count() >= 2);
}

/** A stopped pair can immediately replay, then accept a replacement. */
#[test]
fn stopped_pair_releases_blocked_producer_before_replay_and_replacement() {
    let (cnc, original) = running();
    let state = cnc.registry();
    hold_full_stream(&cnc, &original);
    cnc.stop().unwrap();
    assert!(execution(&state, "stopped"));
    settled(&state);
    // The MDI buffer still owns one reference. The planner must exit before
    // another activation, even though its send was blocked at the hold.
    wait_until(|| original.strong_count() == 1);
    let stopped = position(&state, "X");
    for target in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(
            cnc.play_with_velocity(target),
            Err(Error::Configuration)
        ));
    }
    cnc.play_with_velocity(2.).unwrap();
    wait_until(|| position(&state, "X") > stopped && velocity(&state, "Y") > 0.);
    cnc.stop().unwrap();
    settled(&state);
    wait_until(|| original.strong_count() == 1);

    let replacement = cnc.compile("G01 X2000 F300".into()).unwrap();
    let next = Arc::downgrade(&replacement.program);
    cnc.download_mdi(replacement).unwrap();
    wait_until(|| original.strong_count() == 0);
    cnc.play().unwrap();
    wait_until(|| position(&state, "X") > stopped + 1.);
    cnc.stop().unwrap();
    settled(&state);
    cnc.try_shutdown().unwrap();
    wait_until(|| next.strong_count() == 0);
}

/** Shutdown and a live fault remain terminal after a second activation. */
#[test]
fn second_activation_cannot_bypass_shutdown_or_fault() {
    for fault in [false, true] {
        let (cnc, program) = running();
        let state = cnc.registry();
        cnc.stop().unwrap();
        wait_until(|| program.strong_count() == 1);
        cnc.play_with_velocity(-2.).unwrap();
        wait_until(|| velocity(&state, "X") > 0. && velocity(&state, "Y") < 0.);
        assert!(matches!(cnc.play(), Err(Error::Inhibited)));
        assert!(matches!(cnc.mode(Mode::Auto), Err(Error::Inhibited)));
        let replacement = cnc.compile("G01 X2 F300".into()).unwrap();
        assert!(matches!(
            cnc.download_mdi(replacement),
            Err(Error::Inhibited)
        ));
        if fault {
            assert!(matches!(cnc.set_velocity(f64::NAN), Err(Error::Fault)));
            wait_until(|| state.read("/cnc/fault").unwrap() == "INVALID_REQUEST");
            wait_until(|| execution(&state, "faulted"));
            settled(&state);
            assert!(matches!(
                cnc.play(),
                Err(Error::Inhibited | Error::Unavailable | Error::Fault)
            ));
            assert!(matches!(
                cnc.play_with_velocity(0.),
                Err(Error::Inhibited | Error::Unavailable | Error::Fault)
            ));
            assert!(matches!(
                cnc.set_velocity(0.),
                Err(Error::Inhibited | Error::Unavailable | Error::Fault)
            ));
            assert!(matches!(
                cnc.mode(Mode::Mdi),
                Err(Error::Inhibited | Error::Unavailable | Error::Fault)
            ));
            let replacement = cnc.compile("G01 X2 F300".into()).unwrap();
            assert!(matches!(
                cnc.download_mdi(replacement),
                Err(Error::Inhibited | Error::Unavailable | Error::Fault)
            ));
            assert_eq!(
                cnc.try_shutdown(),
                Err(ShutdownError::Motion("INVALID_REQUEST"))
            );
        } else {
            cnc.try_shutdown().unwrap();
        }
        wait_until(|| program.strong_count() == 0);
    }
}

/** Hold feedback at rest transitions until the test releases the drive. */
struct SettlingBus {
    inner: VirtualBus,
    release: Arc<[AtomicBool; 2]>,
    held: Arc<[AtomicUsize; 2]>,
    reactive_moved: bool,
    reactive_stopping: bool,
}

impl Bus for SettlingBus {
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, cycle, feedback)
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        self.reactive_moved |= commands[1].velocity != 0.;
        self.reactive_stopping |= self.reactive_moved && commands[1].velocity == 0.;
        for (i, stopping) in [
            commands[0].position == 1. && commands[0].velocity == 0.,
            self.reactive_stopping,
        ]
        .into_iter()
        .enumerate()
        {
            if stopping && !self.release[i].load(Ordering::Acquire) {
                feedback[i].velocity = 0.1;
                self.held[i].fetch_add(1, Ordering::Release);
            }
        }
        Ok(())
    }

    fn shutdown(&mut self) {
        self.inner.shutdown();
    }
}

/** Completion follows both children, including a nonzero reactive target. */
#[test]
fn completion_waits_for_reactive_target_and_rest() {
    for target in [0., -3.] {
        let config = Configuration {
            id: "completion".into(),
            axes: ["X", "Y"]
                .map(|id| Axis {
                    id: id.into(),
                    initial: 0.,
                })
                .into(),
            limits: Limits {
                velocity: 10.,
                acceleration: 1000.,
                jerk: 100000.,
                cycle: Duration::from_millis(1),
            },
        };
        let release = Arc::new([AtomicBool::new(false), AtomicBool::new(false)]);
        let held = Arc::new([AtomicUsize::new(0), AtomicUsize::new(0)]);
        let cnc = Controller::builder(
            config,
            SettlingBus {
                inner: VirtualBus::default(),
                release: release.clone(),
                held: held.clone(),
                reactive_moved: false,
                reactive_stopping: false,
            },
            crate::MotionConfig::composite(AxisOwnership::new(2, &[0]).unwrap(), 1, |a, b| {
                a.owns(0) && b.owns(1)
            }),
        )
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .build()
        .unwrap();
        cnc.download_mdi(cnc.compile("G01 X1 F300".into()).unwrap())
            .unwrap();
        cnc.mode(Mode::Mdi).unwrap();
        cnc.play_with_velocity(target).unwrap();
        let state = cnc.registry();
        wait_until(|| held[0].load(Ordering::Acquire) >= 5);
        wait_until(|| position(&state, "X") == 1. && velocity(&state, "X") == 0.1);
        assert!(execution(&state, "running"));
        release[0].store(true, Ordering::Release);
        if target != 0. {
            let y = position(&state, "Y");
            wait_until(|| position(&state, "Y") < y);
            assert!(execution(&state, "running"));
            cnc.set_velocity(0.).unwrap();
            wait_until(|| held[1].load(Ordering::Acquire) >= 5);
            assert!(execution(&state, "running"));
            release[1].store(true, Ordering::Release);
        }
        wait_until(|| execution(&state, "completed"));
        settled(&state);
        cnc.try_shutdown().unwrap();
    }
}

/**
 * Reproduce the final fault report racing a newly queued request. Keep
 * the controller sender alive while the actor drops its request receiver.
 */
#[test]
fn actor_exit_releases_queued_requests_and_preserves_last_reply() {
    let (sender, requests) = bounded(16);
    let (lifetime, exit) = bounded(0);
    let (reply, response) = bounded(1);
    let (last, acknowledged) = bounded(1);
    last.send(Err(Error::Fault)).unwrap();
    drop(last);
    sender.try_send((Request::Play(None), reply)).unwrap();
    drop(requests);
    drop(lifetime);

    assert_eq!(sender.len(), 1);
    assert!(matches!(
        response.try_recv(),
        Err(crossbeam_channel::TryRecvError::Empty)
    ));
    let (done, result) = bounded(1);
    let caller = thread::spawn(move || {
        let pending = wait_for_reply(response, &exit);
        let sent = wait_for_reply(acknowledged, &exit);
        done.send((pending, sent)).unwrap();
    });
    let outcome = result.recv_timeout(Duration::from_secs(2));
    drop(sender);
    caller.join().unwrap();
    assert!(matches!(
        outcome,
        Ok((Err(Error::Unavailable), Err(Error::Fault)))
    ));
}

/**
 * The lifetime channel must wake every clone, including callers entering
 * select concurrently with the actor dropping its last sender.
 */
#[test]
fn actor_exit_wakes_all_waiting_clones() {
    const CALLERS: usize = 8;
    let (sender, requests) = bounded(CALLERS);
    let (lifetime, exit) = bounded(0);
    let (done, results) = bounded(CALLERS);
    let barrier = Arc::new(std::sync::Barrier::new(CALLERS + 1));
    let mut callers = Vec::new();
    for _ in 0..CALLERS {
        let (reply, response) = bounded(1);
        sender.try_send((Request::Play(None), reply)).unwrap();
        let exit = exit.clone();
        let ready = barrier.clone();
        let done = done.clone();
        callers.push(thread::spawn(move || {
            ready.wait();
            done.send(wait_for_reply(response, &exit)).unwrap();
        }));
    }
    barrier.wait();
    drop(requests);
    drop(lifetime);
    let released = (0..CALLERS).all(|_| {
        matches!(
            results.recv_timeout(Duration::from_secs(2)),
            Ok(Err(Error::Unavailable))
        )
    });
    drop(sender);
    for caller in callers {
        caller.join().unwrap();
    }
    assert!(released);
}
