//! Exercise cancellation and resource retirement through the real cyclic owner.

mod activation;
use super::*;
use crate::{
    Axis, Bus, Composite, CycleScheduler, DriveFault, DriveState, Execution, Feedback,
    SchedulingError, SchedulingStatus, Setpoint,
    cycle::{self, Action, Sample, path_clock::Clock},
};
use crossbeam_channel::{Receiver, TryRecvError};
use std::time::Instant;

const TIMEOUT: Duration = Duration::from_secs(5);
const PERIOD: Duration = Duration::from_millis(1);

/**
 * Allow the test to stage the initial exchanges, then run bounded logical ticks.
 */
struct TestScheduler {
    permits: Receiver<()>,
    staged: crossbeam_channel::Sender<()>,
    ticks: usize,
}

impl CycleScheduler for TestScheduler {
    /**
     * Prepare without a platform scheduler.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test",
            fallback: None,
        })
    }

    /**
     * Bound both the staged exchanges and the total worker lifetime.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        self.ticks += 1;
        if self.ticks == 3 {
            let _ = self.staged.send(());
        }
        if self.ticks <= 3 {
            self.permits
                .recv_timeout(TIMEOUT)
                .map_err(|_| SchedulingError::Backend("permit timeout"))?;
        }
        if self.ticks > 2000 {
            return Err(SchedulingError::Backend("cycle limit"));
        }
        Ok(())
    }
}

/**
 * Follow commands immediately and signal when the worker releases the bus.
 */
struct TestBus(crossbeam_channel::Sender<()>);

impl Bus for TestBus {
    /**
     * Initialize stationary drives in machine order.
     */
    fn initialize(
        &mut self,
        axes: &[Axis],
        _: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        for (drive, axis) in feedback.iter_mut().zip(axes) {
            drive.position = axis.initial;
            drive.state = DriveState::Enabled;
        }
        Ok(())
    }

    /**
     * Echo each exchanged command as feedback.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        _outputs: &boundless_sdk::hal::ProcessOutputs,
        feedback: &mut [Feedback],
        _inputs: &mut boundless_sdk::hal::ProcessInputs,
    ) -> Result<(), DriveFault> {
        for (drive, command) in feedback.iter_mut().zip(commands) {
            drive.state = DriveState::Enabled;
            drive.position = command.position;
            drive.velocity = command.velocity;
        }
        Ok(())
    }

    /**
     * Record output shutdown before the worker returns.
     */
    fn shutdown(&mut self) {
        let _ = self.0.send(());
    }
}

/**
 * Wait for the real producer to fill its channel without consuming a point.
 * The long program cannot finish within the channel capacity.
 */
fn blocked_producer() -> (Producer, Stream) {
    let runtime = Arc::new(
        boundless_runtime::Runtime::new(&["X".into()], boundless_standard::dialects::standard)
            .unwrap(),
    );
    let program = Prepared::compile(runtime, "G01 X10000 F600".into()).unwrap();
    let limits = Limits {
        velocity: 100.,
        acceleration: 1000.,
        jerk: 10000.,
        cycle: PERIOD,
    };
    let (producer, stream) = Producer::start(
        &program,
        vec![0.],
        limits,
        AxisOwnership::new(2, &[0]).unwrap(),
    )
    .unwrap();
    wait_full(&stream.points, &stream.terminal);
    (producer, stream)
}

/**
 * Observe a full channel while the planner is still alive.
 */
fn wait_full(points: &Receiver<Positions>, terminal: &Receiver<Result<(), &'static str>>) {
    let deadline = Instant::now() + TIMEOUT;
    while !points.is_full() {
        assert!(
            Instant::now() < deadline,
            "producer did not fill the channel"
        );
        assert!(matches!(terminal.try_recv(), Err(TryRecvError::Empty)));
        thread::sleep(Duration::from_millis(1));
    }
    // Give the producer time to attempt the next send without a consumer.
    assert!(matches!(
        terminal.recv_timeout(Duration::from_millis(20)),
        Err(crossbeam_channel::RecvTimeoutError::Timeout)
    ));
    assert!(points.is_full());
}

/**
 * Supply a short second path for the composite's other axis.
 */
fn peer_stream() -> Stream {
    let (points_sender, points) = bounded(1);
    let (terminal_sender, terminal) = bounded(1);
    points_sender.send([0.; MAX_AXES]).unwrap();
    terminal_sender.send(Ok(())).unwrap();
    Stream {
        ownership: AxisOwnership::new(2, &[1]).unwrap(),
        points,
        terminal,
        ramp: Ramp::new(2),
    }
}

/**
 * A cancelled producer blocked on send exits when composite teardown drops
 * the receiver, including when activation rejects the whole input.
 */
#[test]
fn blocked_producer_exits_after_composite_teardown() {
    for rejected_start in [false, true, false, true] {
        let (producer, stream) = blocked_producer();
        let gate = Arc::downgrade(&producer.0);
        let terminal = stream.terminal.clone();
        let points = stream.points.clone();
        let mut producer = Some(producer);
        if rejected_start {
            // Cancellation alone cannot interrupt a full-channel send.
            drop(producer.take());
            assert!(points.is_full());
            assert!(matches!(terminal.try_recv(), Err(TryRecvError::Empty)));
        }

        let ownership = stream.ownership;
        let sample = Sample::default();
        let pair = Composite::new(
            Clock::new(ownership),
            Clock::new(AxisOwnership::new(2, &[1]).unwrap()),
            &sample.command[..2],
            |_, _| true,
        )
        .unwrap();
        let (actions, incoming) = bounded(2);
        let peer = if rejected_start {
            None
        } else {
            Some(peer_stream())
        };
        actions.send(Action::Start((Some(stream), peer))).unwrap();
        let (reports, received) = bounded(256);
        let (permits, allowed) = bounded(3);
        let (staged, staging) = bounded(1);
        let (shutdown, shutdown_received) = bounded(1);
        let (finished, result) = bounded(1);
        let worker = thread::spawn(move || {
            let outcome = cycle::drive::<false, _>(
                cycle::Owner(TestBus(shutdown)),
                sample,
                2,
                PERIOD,
                pair,
                incoming,
                reports,
                None,
                TestScheduler {
                    permits: allowed,
                    staged,
                    ticks: 0,
                },
                |_| {},
            );
            let _ = finished.send(outcome);
        });
        permits.send(()).unwrap();
        if !rejected_start {
            permits.send(()).unwrap();
            let running = received.recv_timeout(TIMEOUT).unwrap();
            assert_eq!(running.state, Execution::Running);
            staging.recv_timeout(TIMEOUT).unwrap();
            wait_full(&points, &terminal);
            drop(producer.take());
            assert!(matches!(terminal.try_recv(), Err(TryRecvError::Empty)));
            actions.send(Action::Stop).unwrap();
            drop(actions);
            permits.send(()).unwrap();
        } else {
            drop(actions);
        }
        drop(points);
        let outcome = result
            .recv_timeout(TIMEOUT)
            .expect("cyclic worker did not exit");
        worker.join().unwrap();
        shutdown_received.recv_timeout(TIMEOUT).unwrap();
        if rejected_start {
            assert!(matches!(
                outcome,
                Err(crate::ShutdownError::Motion("START_REJECTED"))
            ));
        } else {
            assert!(outcome.is_ok());
        }
        verify_retirement(terminal, gate);
    }
}

/**
 * The producer owns the last gate reference after cancellation. Check both
 * its release and terminal disconnection, even if the clock read the status.
 */
fn verify_retirement(
    terminal: Receiver<Result<(), &'static str>>,
    gate: std::sync::Weak<AtomicU8>,
) {
    if terminal.recv_timeout(TIMEOUT).is_ok() {
        assert!(matches!(
            terminal.recv_timeout(TIMEOUT),
            Err(crossbeam_channel::RecvTimeoutError::Disconnected)
        ));
    } else {
        assert!(matches!(
            terminal.try_recv(),
            Err(TryRecvError::Disconnected)
        ));
    }
    let deadline = Instant::now() + TIMEOUT;
    while gate.strong_count() != 0 {
        assert!(
            Instant::now() < deadline,
            "planner retained its cancellation gate"
        );
        thread::sleep(Duration::from_millis(1));
    }
}

/**
 * Let a blocked send finish with the gate held. Cancellation must also
 * release a planner waiting for resume, even while the receiver still lives.
 */
#[test]
fn cancel_during_feed_hold() {
    let (producer, stream) = blocked_producer();
    let gate = Arc::downgrade(&producer.0);
    producer.hold(true);
    for _ in 0..stream.points.capacity().unwrap() {
        stream.points.recv_timeout(TIMEOUT).unwrap();
    }
    assert!(matches!(
        stream.terminal.try_recv(),
        Err(TryRecvError::Empty)
    ));
    drop(producer);
    verify_retirement(stream.terminal, gate);
    assert!(!stream.points.is_full());
}
