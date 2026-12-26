use boundless_cnc::{
    Axis, AxisOwnership, Bus, Configuration, Controller, CycleScheduler, DriveFault, Error,
    Feedback, Limits, Mode, SchedulingError, SchedulingStatus, Setpoint, ShutdownError,
    StartInputs,
};
use boundless_sim::VirtualBus;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc::{self, Receiver, RecvTimeoutError, Sender},
    },
    thread,
    time::{Duration, Instant},
};

const TIMEOUT: Duration = Duration::from_secs(8);
const ORIGINS: [f64; 5] = [7., 11., -3., 21., 51.];

// One permit advances exactly one HAL exchange. Free running is used only at teardown.
struct Scheduler {
    permits: Receiver<()>,
    free: Arc<AtomicBool>,
}

impl CycleScheduler for Scheduler {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test",
            fallback: None,
        })
    }

    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        while !self.free.load(Ordering::SeqCst) {
            match self.permits.recv_timeout(Duration::from_millis(1)) {
                Ok(()) => {
                    // Give the separate planner thread time to refill its bounded stream.
                    thread::sleep(Duration::from_micros(50));
                    return Ok(());
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => return Ok(()),
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
struct Exchange {
    command: [Setpoint; 5],
    feedback: [Feedback; 5],
    delayed: bool,
}

// The virtual drives track exactly, except for a deterministic settling delay.
struct RecordingBus {
    inner: VirtualBus,
    exchanges: Sender<Exchange>,
    remaining: [usize; 5],
    moving: [bool; 5],
}

impl Bus for RecordingBus {
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        let mut measured = axes.to_vec();
        for (axis, origin) in measured.iter_mut().zip(ORIGINS) {
            axis.initial = origin;
        }
        self.inner.initialize(&measured, cycle, feedback)
    }

    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        let mut delayed = false;
        for i in [1, 2, 3] {
            if commands[i].velocity == 0. && self.moving[i] {
                self.remaining[i] = 4;
            }
            self.moving[i] = commands[i].velocity != 0.;
            if commands[i].velocity == 0. && self.remaining[i] > 0 {
                self.remaining[i] -= 1;
                feedback[i].velocity = 0.1;
                delayed = true;
            }
        }
        let _ = self.exchanges.send(Exchange {
            command: commands.try_into().unwrap(),
            feedback: feedback.try_into().unwrap(),
            delayed,
        });
        Ok(())
    }

    fn shutdown(&mut self) {
        self.inner.shutdown();
    }
}

fn configuration() -> Configuration {
    Configuration {
        id: "composite-test".into(),
        axes: ["X", "U", "R", "V", "Z"]
            .into_iter()
            .map(|name| Axis {
                id: name.into(),
                initial: 0.,
            })
            .collect(),
        limits: Limits {
            velocity: 100.,
            acceleration: 1000.,
            jerk: 10000.,
            cycle: Duration::from_millis(1),
        },
    }
}

fn planned() -> AxisOwnership {
    AxisOwnership::new(5, &[3, 1]).unwrap()
}

struct Machine {
    cnc: Controller,
    permit: Sender<()>,
    exchanges: Receiver<Exchange>,
    free: Arc<AtomicBool>,
    history: Vec<Exchange>,
}

impl Machine {
    fn new() -> Self {
        let (permit, permits) = mpsc::channel();
        let (send, exchanges) = mpsc::channel();
        let free = Arc::new(AtomicBool::new(false));
        let cnc = Controller::builder(
            configuration(),
            RecordingBus {
                inner: VirtualBus::default(),
                exchanges: send,
                remaining: [0; 5],
                moving: [false; 5],
            },
            boundless_cnc::MotionConfig::composite(planned(), 2, |a, b| {
                a == planned() && b == AxisOwnership::new(5, &[2]).unwrap()
            }),
        )
        .dialect(|names| {
            boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
        })
        .scheduler(Scheduler {
            permits,
            free: Arc::clone(&free),
        })
        .cycle_timing(|_| {})
        .build()
        .unwrap();
        Self {
            cnc,
            permit,
            exchanges,
            free,
            history: Vec::new(),
        }
    }

    fn step(&mut self) -> Exchange {
        self.permit.send(()).unwrap();
        let exchange = self.exchanges.recv_timeout(TIMEOUT).expect("exchange");
        self.history.push(exchange);
        exchange
    }

    fn until(&mut self, predicate: impl Fn(&Exchange) -> bool) -> Exchange {
        let deadline = Instant::now() + TIMEOUT;
        loop {
            let exchange = self.step();
            if predicate(&exchange) {
                return exchange;
            }
            assert!(Instant::now() < deadline, "exchange condition timed out");
        }
    }

    // Commands wait for actor acknowledgements; advance the worker while they run.
    fn command(
        &mut self,
        f: impl FnOnce(&Controller) -> Result<(), Error> + Send,
    ) -> Result<(), Error> {
        let cnc = self.cnc.clone();
        let deadline = Instant::now() + TIMEOUT;
        thread::scope(|scope| {
            let (send, receive) = mpsc::channel();
            scope.spawn(move || {
                let _ = send.send(f(&cnc));
            });
            loop {
                match receive.recv_timeout(Duration::from_micros(100)) {
                    Ok(result) => return result,
                    Err(RecvTimeoutError::Disconnected) => panic!("command thread exited"),
                    Err(RecvTimeoutError::Timeout) => {}
                }
                assert!(Instant::now() < deadline, "command timed out");
                if self.permit.send(()).is_err() {
                    return receive
                        .recv_timeout(TIMEOUT)
                        .expect("terminal command reply");
                }
                match self.exchanges.recv_timeout(TIMEOUT) {
                    Ok(exchange) => self.history.push(exchange),
                    Err(RecvTimeoutError::Disconnected) => {
                        return receive
                            .recv_timeout(TIMEOUT)
                            .expect("terminal command reply");
                    }
                    Err(RecvTimeoutError::Timeout) => panic!("exchange timed out"),
                }
            }
        })
    }

    fn check_order(&self) {
        for exchange in &self.history {
            for i in [0, 4] {
                assert_eq!(exchange.command[i].position, ORIGINS[i]);
                assert_eq!(exchange.command[i].velocity, 0.);
                assert_eq!(exchange.feedback[i].position, ORIGINS[i]);
            }
        }
    }

    fn wait_execution(&mut self, state: &str) {
        let registry = self.cnc.registry();
        let deadline = Instant::now() + TIMEOUT;
        loop {
            if registry.read("/cnc/execution").unwrap() == state {
                return;
            }
            assert!(Instant::now() < deadline, "waiting for {state}");
            self.step();
            thread::yield_now();
        }
    }

    fn shutdown(self) {
        self.check_order();
        self.free.store(true, Ordering::SeqCst);
        self.cnc.try_shutdown().unwrap();
    }
}

#[test]
fn planned_and_reactive_reverse_and_finish_independently() {
    let mut machine = Machine::new();
    let program = machine.cnc.compile("G91 G01 U40 V20 F600".into()).unwrap();
    assert!(machine.cnc.compile("G01 R1 F600".into()).is_err());
    machine
        .cnc
        .download_auto("user/composite.bl".into(), program)
        .unwrap();
    machine.cnc.mode(Mode::Auto).unwrap();
    machine.command(|cnc| cnc.play_with_velocity(3.)).unwrap();
    let moving = machine.until(|e| e.command[1].velocity > 0. && e.command[2].velocity > 0.);
    assert!(moving.command[3].velocity > 0.);
    machine.command(|cnc| cnc.set_velocity(-3.)).unwrap();
    let reversed = machine.until(|e| e.command[2].velocity <= -2.99 && e.command[1].velocity > 0.);
    assert!(moving.command[2].velocity > 0. && reversed.command[2].velocity < 0.);
    let endpoint = machine.until(|e| {
        e.command[1].position == 51.
            && e.command[3].position == 41.
            && e.command[1].velocity == 0.
            && e.feedback[1].velocity == 0.
            && e.feedback[3].velocity == 0.
            && e.command[2].velocity < 0.
    });
    // Let the planned child settle and retire while the reactive child runs.
    let mut later = endpoint;
    for _ in 0..12 {
        later = machine.step();
        for i in [1, 3] {
            assert_eq!(later.command[i].velocity, 0.);
            assert_eq!(later.feedback[i].velocity, 0.);
            assert_eq!(later.feedback[i].position, endpoint.command[i].position);
        }
    }
    assert_eq!(later.command[1].position, endpoint.command[1].position);
    assert_eq!(later.command[3].position, endpoint.command[3].position);
    assert!(later.command[2].position < endpoint.command[2].position);
    machine.command(|cnc| cnc.set_velocity(0.)).unwrap();
    machine.until(|e| e.command[2].velocity == 0. && e.feedback[2].velocity == 0.);
    machine.wait_execution("completed");
    machine.shutdown();
}

#[test]
fn pause_resume_stop_settle_and_replay() {
    let mut machine = Machine::new();
    let program = machine.cnc.compile("G91 G01 U40 V20 F600".into()).unwrap();
    machine.cnc.download_mdi(program).unwrap();
    machine.cnc.mode(Mode::Mdi).unwrap();
    machine.command(|cnc| cnc.play()).unwrap();
    machine.until(|e| e.command[1].velocity > 1.);
    machine.command(|cnc| cnc.set_velocity(3.)).unwrap();
    machine.until(|e| e.command[2].velocity >= 2.99 && e.command[1].velocity > 0.);
    assert!(matches!(
        machine.command(|cnc| cnc.play_with_velocity(1.)),
        Err(Error::Inhibited)
    ));
    machine.command(|cnc| cnc.pause()).unwrap();
    let held = *machine.history.last().unwrap();
    for i in [1, 2, 3] {
        assert_eq!(held.command[i].velocity, 0.);
        assert_eq!(held.feedback[i].velocity, 0.);
    }
    assert!(machine.history.iter().any(|e| e.delayed));
    assert!(matches!(
        machine.command(|cnc| cnc.set_velocity(1.)),
        Err(Error::Inhibited)
    ));
    machine.command(|cnc| cnc.play()).unwrap();
    let resumed = machine.until(|e| e.command[1].velocity > 0. && e.command[2].velocity > 0.);
    assert!(resumed.command[1].position > held.command[1].position);
    machine.command(|cnc| cnc.stop()).unwrap();
    let stopped = *machine.history.last().unwrap();
    for i in [1, 2, 3] {
        assert_eq!(stopped.command[i].velocity, 0.);
        assert_eq!(stopped.feedback[i].velocity, 0.);
    }
    machine.command(|cnc| cnc.play_with_velocity(-2.)).unwrap();
    let replay = machine.until(|e| e.command[1].velocity > 0. && e.command[2].velocity < 0.);
    assert!(replay.command[1].position > stopped.command[1].position);
    machine.command(|cnc| cnc.stop()).unwrap();
    machine.command(|cnc| cnc.play()).unwrap();
    machine.until(|e| e.command[1].velocity > 0.);
    machine.command(|cnc| cnc.set_velocity(1.)).unwrap();
    machine.command(|cnc| cnc.stop()).unwrap();
    machine.shutdown();
}

#[test]
fn initial_velocity_is_validated() {
    let mut machine = Machine::new();
    let program = machine.cnc.compile("G91 G01 U40 V20 F600".into()).unwrap();
    machine.cnc.download_mdi(program).unwrap();
    machine.cnc.mode(Mode::Mdi).unwrap();
    let before = machine.step();
    for target in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(
            machine.command(|cnc| cnc.play_with_velocity(target)),
            Err(Error::Configuration)
        ));
        let after = machine.step();
        assert_eq!(after.command, before.command);
        assert_eq!(after.feedback, before.feedback);
    }
    assert!(matches!(
        machine.command(|cnc| cnc.set_velocity(1.)),
        Err(Error::Inhibited)
    ));
    machine.command(|cnc| cnc.play_with_velocity(0.)).unwrap();
    machine.command(|cnc| cnc.stop()).unwrap();
    machine.shutdown();
}

#[test]
fn distinct_programs_replay_after_completion_and_stop() {
    let mut machine = Machine::new();
    let auto = machine.cnc.compile("G90 G01 U15 V23 F600".into()).unwrap();
    let mdi = machine.cnc.compile("G90 G01 U9 V19 F600".into()).unwrap();
    machine
        .cnc
        .download_auto("user/first.bl".into(), auto)
        .unwrap();
    machine.cnc.download_mdi(mdi).unwrap();
    machine.cnc.mode(Mode::Auto).unwrap();

    machine.command(|cnc| cnc.play_with_velocity(2.)).unwrap();
    machine.until(|e| {
        e.command[1].position == 15.
            && e.command[3].position == 23.
            && e.command[1].velocity == 0.
            && e.command[2].velocity > 0.
    });
    for _ in 0..10 {
        let e = machine.step();
        assert_eq!(e.command[1].position, 15.);
        assert_eq!(e.command[3].position, 23.);
        assert!(e.command[2].velocity > 0.);
    }
    assert_eq!(
        machine.cnc.registry().read("/cnc/execution").unwrap(),
        "running"
    );
    machine.command(|cnc| cnc.set_velocity(0.)).unwrap();
    machine.wait_execution("completed");
    assert!(
        machine
            .history
            .iter()
            .any(|e| e.command[2].velocity == 0. && e.feedback[2].velocity != 0.)
    );
    let completed = *machine.history.last().unwrap();
    for i in [1, 2, 3] {
        assert_eq!(completed.command[i].velocity, 0.);
        assert_eq!(completed.feedback[i].velocity, 0.);
    }
    machine.cnc.mode(Mode::Mdi).unwrap();
    machine.command(|cnc| cnc.play_with_velocity(-1.)).unwrap();
    let moving = machine.until(|e| e.command[1].velocity < 0. && e.command[2].velocity < 0.);
    assert!(moving.command[1].position < 15.);
    machine.command(|cnc| cnc.stop()).unwrap();
    let stopped = *machine.history.last().unwrap();
    machine.command(|cnc| cnc.play()).unwrap();
    machine.until(|e| e.command[1].velocity < 0.);
    machine.wait_execution("completed");
    let final_sample = *machine.history.last().unwrap();
    assert_eq!(final_sample.command[1].position, 9.);
    assert_eq!(final_sample.command[3].position, 19.);
    assert_eq!(
        final_sample.command[2].position,
        stopped.command[2].position
    );
    machine.shutdown();
}

#[test]
fn restart_is_rejected_until_stop_settles() {
    let mut machine = Machine::new();
    let program = machine.cnc.compile("G91 G01 U40 V20 F600".into()).unwrap();
    machine.cnc.download_mdi(program).unwrap();
    machine.cnc.mode(Mode::Mdi).unwrap();
    machine.command(|cnc| cnc.play_with_velocity(3.)).unwrap();
    machine.until(|e| e.command[1].velocity > 1. && e.command[2].velocity > 1.);
    let cnc = machine.cnc.clone();
    let registry = cnc.registry();
    thread::scope(|scope| {
        let stop = scope.spawn(|| cnc.stop());
        let deadline = Instant::now() + TIMEOUT;
        while registry.read("/cnc/execution").unwrap() != "stopping" {
            assert!(Instant::now() < deadline);
            thread::yield_now();
        }
        let play = cnc.play();
        let target = cnc.play_with_velocity(1.);
        let update = cnc.set_velocity(1.);
        let explicit = [
            cnc.start(),
            cnc.start_with(StartInputs::reactive_velocity(1.)),
            cnc.resume(),
            cnc.reactive().unwrap().set_velocity(1.),
        ];
        // Continue exchanges until the stop acknowledgement can arrive.
        while !stop.is_finished() {
            assert!(Instant::now() < deadline);
            machine.step();
        }
        stop.join().unwrap().unwrap();
        assert!(matches!(play, Err(Error::Inhibited)));
        assert!(matches!(target, Err(Error::Inhibited)));
        assert!(matches!(update, Err(Error::Inhibited)));
        for result in explicit {
            assert!(matches!(result, Err(Error::Inhibited)));
        }
    });
    machine.command(|cnc| cnc.play()).unwrap();
    machine.until(|e| e.command[1].velocity > 0.);
    machine.command(|cnc| cnc.stop()).unwrap();
    machine.shutdown();
}

#[test]
fn fault_cannot_restart() {
    let mut machine = Machine::new();
    let program = machine.cnc.compile("G91 G01 U40 V20 F600".into()).unwrap();
    machine.cnc.download_mdi(program).unwrap();
    machine.cnc.mode(Mode::Mdi).unwrap();
    machine.command(|cnc| cnc.play_with_velocity(3.)).unwrap();
    machine.until(|e| e.command[1].velocity > 1. && e.command[2].velocity > 1.);
    assert!(matches!(
        machine.command(|cnc| cnc.reactive()?.set_velocity(f64::NAN)),
        Err(Error::Fault)
    ));
    assert_eq!(
        machine.cnc.registry().read("/cnc/execution").unwrap(),
        "faulted"
    );
    assert!(matches!(
        machine.cnc.play(),
        Err(Error::Inhibited | Error::Unavailable)
    ));
    assert!(matches!(
        machine.cnc.play_with_velocity(1.),
        Err(Error::Inhibited | Error::Unavailable)
    ));
    assert!(matches!(
        machine.cnc.set_velocity(1.),
        Err(Error::Inhibited | Error::Unavailable)
    ));
    for result in [
        machine.cnc.start(),
        machine.cnc.resume(),
        machine.cnc.reactive().unwrap().set_velocity(1.),
    ] {
        assert!(matches!(result, Err(Error::Inhibited | Error::Unavailable)));
    }
    let replacement = machine.cnc.compile("G01 U2 V3 F600".into()).unwrap();
    assert!(matches!(
        machine.cnc.download_mdi(replacement),
        Err(Error::Inhibited | Error::Unavailable)
    ));
    machine.check_order();
    machine.free.store(true, Ordering::SeqCst);
    assert_eq!(
        machine.cnc.try_shutdown(),
        Err(ShutdownError::Motion("INVALID_REQUEST"))
    );
}

/**
 * Load a short relative move for explicit command tests.
 */
fn load_explicit(machine: &Machine) {
    let program = machine.cnc.compile("G91 G01 U40 V20 F600".into()).unwrap();
    machine.cnc.download_mdi(program).unwrap();
    machine.cnc.mode(Mode::Mdi).unwrap();
}

/**
 * Start both children together, retarget, hold, and resume the same run.
 */
#[test]
fn explicit_start_pause_resume_and_retarget() {
    let mut machine = Machine::new();
    load_explicit(&machine);
    assert!(matches!(
        machine.command(|cnc| cnc.resume()),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        machine.command(|cnc| cnc.reactive()?.set_velocity(1.)),
        Err(Error::Inhibited)
    ));
    machine
        .command(|cnc| cnc.start_with(StartInputs::reactive_velocity(3.)))
        .unwrap();
    let moving = machine.until(|e| e.command[1].velocity > 1. && e.command[2].velocity > 1.);
    assert!(moving.command[3].velocity > 0.);
    assert!(matches!(
        machine.command(|cnc| cnc.start()),
        Err(Error::Inhibited)
    ));
    machine
        .command(|cnc| cnc.reactive()?.set_velocity(-3.))
        .unwrap();
    machine.until(|e| e.command[2].velocity <= -2.99 && e.command[1].velocity > 0.);
    machine.command(|cnc| cnc.pause()).unwrap();
    let held = *machine.history.last().unwrap();
    for i in [1, 2, 3] {
        assert_eq!(held.command[i].velocity, 0.);
        assert_eq!(held.feedback[i].velocity, 0.);
    }
    assert!(matches!(
        machine.command(|cnc| cnc.reactive()?.set_velocity(1.)),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        machine.command(|cnc| cnc.start()),
        Err(Error::Inhibited)
    ));
    machine.command(|cnc| cnc.resume()).unwrap();
    let resumed = machine.until(|e| e.command[1].velocity > 0. && e.command[2].velocity < 0.);
    assert!(resumed.command[1].position > held.command[1].position);
    assert!(matches!(
        machine.command(|cnc| cnc.resume()),
        Err(Error::Inhibited)
    ));
    machine.command(|cnc| cnc.stop()).unwrap();
    machine.shutdown();
}

/**
 * Invalid initial targets leave the machine stationary. Default start uses zero.
 * Completion and stop require a fresh start and cannot be resumed or retargeted.
 */
#[test]
fn explicit_terminal_states_require_fresh_start() {
    let mut machine = Machine::new();
    load_explicit(&machine);
    let before = machine.step();
    for target in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(
            machine.command(|cnc| cnc.start_with(StartInputs::reactive_velocity(target))),
            Err(Error::Configuration)
        ));
        let after = machine.step();
        assert_eq!(after.command, before.command);
        assert_eq!(after.feedback, before.feedback);
    }
    machine.command(|cnc| cnc.start()).unwrap();
    machine.until(|e| {
        e.command[1].position == 51. && e.command[3].position == 41. && e.command[1].velocity == 0.
    });
    machine.wait_execution("completed");
    let completed = *machine.history.last().unwrap();
    for _ in 0..8 {
        let held = machine.step();
        assert_eq!(held.command, completed.command);
    }
    assert!(matches!(
        machine.command(|cnc| cnc.resume()),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        machine.command(|cnc| cnc.reactive()?.set_velocity(2.)),
        Err(Error::Inhibited)
    ));
    machine
        .command(|cnc| cnc.start_with(StartInputs::reactive_velocity(-2.)))
        .unwrap();
    let replay = machine.until(|e| e.command[1].velocity > 0. && e.command[2].velocity < 0.);
    assert!(replay.command[1].position > completed.command[1].position);
    machine.command(|cnc| cnc.stop()).unwrap();
    let stopped = *machine.history.last().unwrap();
    assert!(matches!(
        machine.command(|cnc| cnc.resume()),
        Err(Error::Inhibited)
    ));
    assert!(matches!(
        machine.command(|cnc| cnc.reactive()?.set_velocity(2.)),
        Err(Error::Inhibited)
    ));
    for _ in 0..8 {
        assert_eq!(machine.step().command, stopped.command);
    }
    machine.command(|cnc| cnc.start()).unwrap();
    let restarted = machine.until(|e| e.command[1].velocity > 0.);
    assert_eq!(restarted.command[2].position, stopped.command[2].position);
    assert_eq!(restarted.command[2].velocity, 0.);
    machine.command(|cnc| cnc.stop()).unwrap();
    machine.shutdown();
}

/**
 * A stream can expire while the planned path continues. Natural completion
 * revokes the publisher even though the reactive child was still running.
 */
#[test]
fn streaming_expires_and_cannot_cross_composite_runs() {
    let mut machine = Machine::new();
    load_explicit(&machine);
    machine.command(|cnc| cnc.start()).unwrap();
    let tx = machine
        .cnc
        .reactive()
        .unwrap()
        .velocity_stream(200)
        .unwrap();
    tx.publish(-2.).unwrap();
    machine.until(|e| e.command[2].velocity < -1.);
    machine.until(|e| e.command[2].velocity == 0. && e.command[1].velocity > 0.);
    machine.wait_execution("completed");
    assert!(matches!(tx.publish(1.), Err(Error::Inhibited)));
    machine.command(|cnc| cnc.start()).unwrap();
    let fresh = machine
        .cnc
        .reactive()
        .unwrap()
        .velocity_stream(200)
        .unwrap();
    assert!(matches!(tx.publish(1.), Err(Error::Inhibited)));
    fresh.publish(2.).unwrap();
    machine.until(|e| e.command[2].velocity > 1.);
    machine
        .command(|cnc| cnc.reactive()?.set_velocity(-2.))
        .unwrap();
    assert!(matches!(fresh.publish(1.), Err(Error::Inhibited)));
    machine.until(|e| e.command[2].velocity < -1.);
    machine.command(|cnc| cnc.stop()).unwrap();
    machine.shutdown();
}
