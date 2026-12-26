//! Synthetic motion requests evaluated without a planner, stream or hardware.

use super::{Action, MotionExecution, Sample};
use crate::{CycleContext, Execution, MotionOutput, MotionSource, Setpoint};
use std::time::Duration;

const PERIOD: Duration = Duration::from_millis(1);

/**
 * A normalized request drives the second axis at up to two units per second.
 * This test fixture has no physical braking model and is unsuitable for hardware.
 */
struct ReactiveSource {
    request: f64,
    commands: [Setpoint; 2],
    state: Execution,
}

impl Default for ReactiveSource {
    /**
     * Start idle with a fixed two-axis output buffer.
     */
    fn default() -> Self {
        Self {
            request: 0.,
            commands: [Setpoint::default(); 2],
            state: Execution::Empty,
        }
    }
}

impl MotionSource for ReactiveSource {
    /**
     * Hold the first axis and inhibit reversal while feedback still indicates
     * motion in the opposite direction to the request.
     */
    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_> {
        let [held, moving] = context.feedback else {
            return MotionOutput::Fault("AXIS_COUNT");
        };
        // The worker fixture mirrors feedback into process channels.
        if context.inputs.exchange() != 0 {
            assert_eq!(
                context.inputs.numeric(0).unwrap().value(),
                Some(moving.position)
            );
            assert_eq!(
                context.inputs.digital(0).unwrap().value(),
                Some(moving.velocity != 0.)
            );
        }
        if !(-1.0..=1.0).contains(&self.request) {
            return MotionOutput::Fault("INVALID_REQUEST");
        }
        let reversing = (moving.velocity > 0. && self.request < 0.)
            || (moving.velocity < 0. && self.request > 0.);
        let velocity = if context.state == Execution::Running && !reversing {
            2. * self.request
        } else {
            0.
        };
        self.commands[0].position = held.position;
        self.commands[1] = Setpoint {
            position: moving.position + velocity * context.period.as_secs_f64(),
            velocity,
        };
        MotionOutput::Command(&self.commands)
    }
}

impl MotionExecution for ReactiveSource {
    type Start = f64;

    /**
     * Report the synthetic lifecycle state.
     */
    fn status(&self) -> (Execution, Option<&'static str>) {
        (self.state, None)
    }

    /**
     * Stop requesting motion while holding or stopping.
     */
    fn apply(&mut self, action: Action<Self::Start>, _: &Sample) {
        self.state = match action {
            Action::Start(request) if !self.state.active() => {
                self.request = request;
                Execution::Running
            }
            Action::Pause if self.state == Execution::Running => Execution::Pausing,
            Action::Resume if self.state == Execution::Paused => Execution::Running,
            Action::Stop if self.state.active() => Execution::Stopping,
            _ => self.state,
        };
    }

    /**
     * Exercise the same preparation path as planned execution.
     */
    fn prepare(&mut self, sample: &mut Sample, count: usize, period: Duration) {
        assert_eq!(sample.inputs.exchange(), sample.cycles);
        assert!(matches!(
            sample.prepare_motion(self, count, period, self.state),
            MotionOutput::Command(_)
        ));
    }

    /**
     * Require a settled exchange before acknowledging a pause or stop.
     */
    fn settle(&mut self, sample: &Sample, count: usize, _: f64) {
        if sample.settled(count) {
            self.state = match self.state {
                Execution::Pausing => Execution::Paused,
                Execution::Stopping => Execution::Stopped,
                state => state,
            };
        }
    }
}

/**
 * Change the request between adjacent ticks. The reverse request takes effect
 * immediately, but the reverse command waits for stationary feedback.
 */
#[test]
fn responds_to_each_cycle_request_without_a_producer() {
    let mut sample = Sample::default();
    sample.feedback[0].position = 10.;
    sample.feedback[1].position = -20.;
    let sentinel = Setpoint {
        position: 123.,
        velocity: 456.,
    };
    sample.command[2..].fill(sentinel);
    let mut source = ReactiveSource::default();

    // Request, measured velocity, expected commanded velocity, expected position.
    let ticks = [
        (1., 0., 2., -19.998),
        (0.5, 2., 1., -19.997),
        (-1., 1., 0., -19.997),
        (-1., 0.1, 0., -19.997),
        (-1., 0., -2., -19.999),
        (0., -2., 0., -19.999),
        (-0.25, 0., -0.5, -19.9995),
    ];
    for (request, measured, velocity, position) in ticks {
        source.request = request;
        sample.feedback[1].velocity = measured;
        let output = sample.prepare_motion(&mut source, 2, PERIOD, Execution::Running);
        assert_eq!(output, MotionOutput::Command(&sample.command[..2]));
        assert_eq!(sample.command[0].position, 10.);
        assert_eq!(sample.command[0].velocity, 0.);
        assert_eq!(sample.command[1].velocity, velocity);
        assert!((sample.command[1].position - position).abs() < 1e-12);
        assert!(
            sample.command[2..]
                .iter()
                .all(|command| *command == sentinel)
        );
        sample.feedback[1].position = sample.command[1].position;
    }
}

/**
 * Reject invalid requests without overwriting the last prepared command.
 */
#[test]
fn rejects_invalid_requests() {
    let mut sample = Sample::default();
    let mut source = ReactiveSource::default();
    sample.command[1].position = 7.;
    let original = sample.command;
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1.01, -1.01] {
        source.request = invalid;
        assert_eq!(
            sample.prepare_motion(&mut source, 2, PERIOD, Execution::Running),
            MotionOutput::Fault("INVALID_REQUEST")
        );
        assert_eq!(sample.command, original);
    }
}

/**
 * A source returning too few setpoints must not partially update the batch.
 */
#[test]
fn rejects_incomplete_commands() {
    struct Incomplete;

    impl MotionSource for Incomplete {
        /**
         * Deliberately omit the second axis to exercise the cyclic boundary.
         */
        fn evaluate(&mut self, _: CycleContext<'_>) -> MotionOutput<'_> {
            MotionOutput::Command(&[Setpoint {
                position: 1.,
                velocity: 0.,
            }])
        }
    }

    let mut sample = Sample::default();
    let original = sample.command;
    assert_eq!(
        sample.prepare_motion(&mut Incomplete, 2, PERIOD, Execution::Running),
        MotionOutput::Fault("AXIS_COUNT")
    );
    assert_eq!(sample.command, original);
}

/**
 * Exercise the actual worker. Feedback lags the stop command by one exchange.
 */
#[test]
fn worker_waits_for_stop_feedback() {
    use crate::{
        Axis, Bus, CycleScheduler, DriveFault, DriveState, Feedback, SchedulingError,
        SchedulingStatus,
    };
    use crossbeam_channel::bounded;
    use std::time::Instant;

    struct LagBus(usize);

    impl Bus for LagBus {
        /**
         * Initialize stationary drives in the supplied order.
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
         * Follow positions immediately but retain the previous velocity
         * during the first stationary exchange after motion.
         */
        fn layout(&self) -> crate::ProcessLayout {
            crate::ProcessLayout {
                inputs: crate::Channels {
                    numeric: 1,
                    digital: 1,
                    integer: 0,
                },
                ..Default::default()
            }
        }

        /** Echo the delayed drive measurement in both process channels. */
        fn exchange(
            &mut self,
            commands: &[Setpoint],
            _: &crate::ProcessOutputs,
            feedback: &mut [Feedback],
            inputs: &mut crate::ProcessInputs,
        ) -> Result<(), DriveFault> {
            self.0 += 1;
            for (drive, command) in feedback.iter_mut().zip(commands) {
                drive.position = command.position;
                if self.0 != 3 {
                    drive.velocity = command.velocity;
                }
            }
            assert_eq!(self.0 as u64, inputs.exchange());
            inputs.set_numeric(0, boundless_hal::Sample::Value(feedback[1].position))?;
            inputs.set_digital(0, boundless_hal::Sample::Value(feedback[1].velocity != 0.))
        }

        /**
         * No hardware is attached.
         */
        fn shutdown(&mut self) {}
    }

    struct BoundedScheduler(usize);

    impl CycleScheduler for BoundedScheduler {
        /**
         * Use logical ticks without sleeping.
         */
        fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
            Ok(SchedulingStatus {
                policy: "test",
                fallback: None,
            })
        }

        /**
         * Fail if the worker has not exited after the expected exchanges.
         */
        fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
            self.0 += 1;
            if self.0 > 5 {
                return Err(SchedulingError::Backend("cycle limit"));
            }
            Ok(())
        }
    }

    let mut bus = super::Owner(LagBus(0));
    let axes = [
        Axis {
            id: "X".into(),
            initial: 7.,
        },
        Axis {
            id: "Y".into(),
            initial: 0.,
        },
    ];
    let sample = bus.initialize(&axes, PERIOD).unwrap();
    let (actions, incoming) = bounded(3);
    // Repeat Stop during the delayed exchange, then disconnect for shutdown.
    for action in [Action::Start(1.), Action::Stop, Action::Stop] {
        actions.try_send(action).unwrap();
    }
    drop(actions);
    let (reports, received) = bounded(6);
    super::drive::<false, _>(
        bus,
        sample,
        2,
        PERIOD,
        ReactiveSource::default(),
        incoming,
        reports,
        None,
        BoundedScheduler(0),
        |_| {},
    )
    .unwrap();

    let running = received.try_recv().unwrap();
    assert_eq!(running.state, Execution::Running);
    assert_eq!(running.sample.sequence, 1);
    assert_eq!(running.sample.command[0].position, 7.);
    assert_eq!(running.sample.command[1].position, 0.002);
    assert_eq!(running.sample.command[1].velocity, 2.);
    let braking = received.try_recv().unwrap();
    assert_eq!(braking.state, Execution::Stopping);
    assert_eq!(braking.sample.command[1].velocity, 0.);
    assert_eq!(braking.sample.feedback[1].velocity, 2.);
    assert_eq!(braking.sample.cycles, 3);
    assert_eq!(braking.sample.inputs.channels(), crate::Channels::default());
    let stopped = received.try_recv().unwrap();
    assert_eq!(stopped.state, Execution::Stopped);
    assert_eq!(stopped.sample.cycles, 4);
    assert_eq!(stopped.sample.feedback[1].velocity, 0.);
    assert_eq!(stopped.sample.feedback[1].position, 0.002);
    assert!(stopped.sample.settled(2));
    assert!(received.try_recv().is_err());
}
