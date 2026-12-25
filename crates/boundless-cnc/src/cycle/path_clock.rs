//! Logical path advancement, feed holds and feedback settling.

use super::{Action, MotionExecution, Sample};
use crate::{
    AxisOwnership, AxisOwnershipError, CycleContext, Execution, MotionOutput, MotionSource,
    Setpoint,
    machine::MAX_AXES,
    producer::{Positions, Stream},
};
use crossbeam_channel::{Sender, TryRecvError, TrySendError};
use std::time::Duration;

/**
 * Fault raised when the running producer exhausts its braking margin.
 */
const MOTION_UNDERRUN: &str = "MOTION_UNDERRUN";

/**
 * A stationary cursor can resume. A drained cursor has issued its last command.
 */
#[derive(Clone, Copy, PartialEq, Eq)]
enum Cursor {
    Stationary,
    Moving,
    Drained,
}

/**
 * Path clock and interpolation state owned by the cyclic hardware loop.
 */
pub(crate) struct Clock {
    /**
     * Fixed mapping from compact path samples to machine command slots.
     */
    ownership: AxisOwnership,
    /**
     * Stream supplying logical path samples.
     */
    source: Option<Stream>,
    /** Controller-owned clocks return their stream to the actor. */
    retirement: Option<Sender<Stream>>,
    /** Raw composite workers retain their stream through teardown. */
    retained: bool,
    /**
     * Observed producer completion or failure.
     */
    terminal: Option<Result<(), &'static str>>,
    /**
     * Four samples used for cubic interpolation.
     */
    history: [Positions; 4],
    /**
     * Source-owned output. Previous positions seed the next velocity difference.
     */
    commands: [Setpoint; MAX_AXES],
    /**
     * Number of buffered samples ahead of the cursor.
     */
    future: usize,
    /**
     * Fractional progress through the current sample interval.
     */
    fraction: f64,
    /**
     * Progress of the logical path, independent of drive settling.
     */
    cursor: Cursor,
    /**
     * Cycle count spent waiting for initial buffering.
     */
    waiting: usize,
    /**
     * Cycle count spent waiting for feedback to settle.
     */
    settling: usize,
    /**
     * Current motion lifecycle state.
     */
    state: Execution,
    /**
     * Latched fault code, if any.
     */
    fault: Option<&'static str>,
}

impl Clock {
    /** Use the same origin as the producer when seeding interpolation. */
    fn begin(&mut self, source: Stream, sample: &Sample, composed: bool) {
        if source.ownership != self.ownership {
            self.state = Execution::Faulted;
            self.fault = Some("AXIS_OWNERSHIP");
            return;
        }
        self.reset();
        self.retained = composed;
        let mut initial = [0.; MAX_AXES];
        for (coordinate, axis) in self.ownership.indices().enumerate() {
            initial[coordinate] = if composed && self.retirement.is_some() {
                sample.command[axis].position
            } else {
                sample.feedback[axis].position
            };
        }
        self.history = [initial; 4];
        self.commands = sample.command;
        self.source = Some(source);
        self.state = Execution::Running;
    }

    /** Bind the one-slot retirement channel for the worker lifetime. */
    pub(crate) fn persistent(ownership: AxisOwnership, retirement: Sender<Stream>) -> Self {
        Self {
            retirement: Some(retirement),
            ..Self::new(ownership)
        }
    }

    /** Reset only after ownership of the previous stream has transferred. */
    pub(crate) fn reset(&mut self) {
        debug_assert!(self.source.is_none());
        *self = Self {
            retirement: self.retirement.take(),
            ..Self::new(self.ownership)
        };
    }

    /** A disconnected actor is shutting down. Keep the stream until teardown. */
    fn retire(&mut self) {
        if let Some(retired) = &self.retirement {
            if let Some(stream) = self.source.take() {
                match retired.try_send(stream) {
                    Ok(()) => {}
                    Err(TrySendError::Disconnected(stream)) => self.source = Some(stream),
                    Err(TrySendError::Full(stream)) => {
                        self.source = Some(stream);
                        self.state = Execution::Faulted;
                        self.fault = Some("RETIREMENT_FULL");
                    }
                }
            }
        } else if !self.retained {
            self.source = None;
        }
    }

    /**
     * Create an idle clock with no attached path.
     */
    pub(crate) fn new(ownership: AxisOwnership) -> Self {
        Self {
            ownership,
            source: None,
            retirement: None,
            retained: false,
            terminal: None,
            history: [[0.; MAX_AXES]; 4],
            commands: [Setpoint::default(); MAX_AXES],
            future: 0,
            fraction: 0.,
            cursor: Cursor::Stationary,
            waiting: 0,
            settling: 0,
            state: Execution::Empty,
            fault: None,
        }
    }
    /**
     * Bind a prebuffered operation at the last commanded stationary origin.
     */
    pub(crate) fn start_prepared(&mut self, stream: Stream, sample: &Sample) {
        // Keep even an invalid stream alive until the clock is retired outside
        // the cycle. Admission normally checks ownership before this call.
        if stream.ownership != self.ownership {
            self.source = Some(stream);
            self.retained = true;
            self.state = Execution::Faulted;
            self.fault = Some("AXIS_OWNERSHIP");
            return;
        }
        self.begin(stream, sample, true);
        for (coordinate, axis) in self.ownership.indices().enumerate() {
            for point in &mut self.history {
                point[coordinate] = sample.command[axis].position;
            }
        }
    }
}

impl MotionExecution for Clock {
    type Start = Stream;

    /**
     * Expose the path lifecycle and any fault latched during braking.
     */
    fn status(&self) -> (Execution, Option<&'static str>) {
        (self.state, self.fault)
    }

    /**
     * A coordinated path accepts one matching stream and no replacement.
     */
    fn validate_start(&self, input: &Stream, _: &Sample) -> Result<(), &'static str> {
        if self.state != Execution::Empty {
            return Err("START_REJECTED");
        }
        if input.ownership != self.ownership {
            return Err("AXIS_OWNERSHIP");
        }
        Ok(())
    }

    /**
     * Transfer one stream into a newly admitted pair.
     */
    fn start_composed(&mut self, input: Stream, sample: &Sample) {
        self.begin(input, sample, true);
    }

    /**
     * Apply a lifecycle command when permitted by the current state.
     * Preserve the fractional cursor across feed holds.
     */
    fn apply(&mut self, action: Action<Self::Start>, sample: &Sample) {
        match action {
            Action::Start(source) if !self.state.active() && self.fault.is_none() => {
                self.begin(source, sample, false);
            }
            Action::Pause if self.state == Execution::Running => self.state = Execution::Pausing,
            Action::Resume if self.state == Execution::Paused => self.state = Execution::Running,
            Action::Stop if self.state.active() => self.state = Execution::Stopping,
            _ => {}
        }
    }

    /**
     * Prepare only owned axes. A latched fault must allow the ramp to
     * deliver its remaining braking commands before feedback can settle.
     */
    fn prepare(&mut self, sample: &mut Sample, count: usize, period: Duration) {
        if self.state == Execution::Faulted {
            return;
        }
        if count != self.ownership.axis_count() {
            self.state = Execution::Faulted;
            self.fault = Some("AXIS_COUNT");
            return;
        }
        let previous_fault = self.fault;
        for axis in self.ownership.indices() {
            sample.command[axis].velocity = 0.;
        }
        match sample.prepare_motion(self, count, period, self.state) {
            MotionOutput::Command(_) | MotionOutput::Pending | MotionOutput::Completed => {}
            MotionOutput::Fault(code) => self.fault = Some(code),
        }
        if self.fault.is_some() {
            if previous_fault.is_none()
                && self.terminal.is_none()
                && self.fault == Some(MOTION_UNDERRUN)
            {
                sample.underruns += 1;
            }
            self.state = Execution::Stopping;
        }
    }

    /**
     * Do not acknowledge motion until feedback settles. Bound the wait
     * independently from time spent advancing the path or prebuffering.
     */
    fn settle(&mut self, sample: &Sample, _count: usize, seconds: f64) {
        if self.cursor == Cursor::Moving
            || !(matches!(self.state, Execution::Pausing | Execution::Stopping)
                || self.state == Execution::Running && self.cursor == Cursor::Drained)
        {
            self.settling = 0;
            return;
        }
        if !sample.settled_axes(self.ownership.indices()) {
            self.settling += 1;
            if self.settling as f64 * seconds < 2. {
                return;
            }
            self.fault = Some("SETTLE_TIMEOUT");
        }
        self.settling = 0;
        self.state = if self.fault.is_some() {
            Execution::Faulted
        } else {
            match self.state {
                Execution::Stopping => Execution::Stopped,
                Execution::Pausing => Execution::Paused,
                _ => Execution::Completed,
            }
        };
        if self.state != Execution::Paused {
            self.retire();
        }
    }
}

impl MotionSource for Clock {
    /**
     * Validate the configured mapping against the full machine width.
     */
    fn axis_ownership(&self, axis_count: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        if axis_count != self.ownership.axis_count() {
            return Err(AxisOwnershipError::AxisCountMismatch);
        }
        Ok(self.ownership)
    }

    /**
     * Keep sufficient buffered path for a controlled stop even if generation
     * stalls. A successful terminal message follows every enqueued point.
     */
    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_> {
        if context.feedback.len() != self.ownership.axis_count() {
            return MotionOutput::Fault("AXIS_COUNT");
        }
        if self.cursor == Cursor::Drained {
            return self
                .fault
                .map_or(MotionOutput::Completed, MotionOutput::Fault);
        }
        let Some(stream) = &mut self.source else {
            return MotionOutput::Pending;
        };
        if context.state == Execution::Paused {
            return MotionOutput::Pending;
        }
        let seconds = context.period.as_secs_f64();
        let available = stream.points.len();
        if self.terminal.is_none() {
            self.terminal = match stream.terminal.try_recv() {
                Ok(status) => Some(status),
                Err(TryRecvError::Disconnected) => Some(Err("RUNTIME_FAULT")),
                _ => None,
            };
        }
        if self.fault.is_none() {
            if let Some(Err(code)) = self.terminal {
                if self.cursor == Cursor::Stationary {
                    return MotionOutput::Fault(code);
                }
                // While moving, latch the fault and keep issuing braking commands.
                self.fault = Some(code);
            } else if self.terminal.is_none() && context.state == Execution::Running {
                if self.cursor == Cursor::Stationary && available < stream.ramp.reserve() + 64 {
                    self.waiting += 1;
                    if self.waiting as f64 * seconds < 5. {
                        return MotionOutput::Pending;
                    }
                    return MotionOutput::Fault("PLANNER_TIMEOUT");
                }
                if available < stream.ramp.reserve() {
                    self.fault = Some(MOTION_UNDERRUN);
                }
            }
        }
        let running = context.state == Execution::Running && self.fault.is_none();
        if self.cursor == Cursor::Stationary {
            if !running {
                return self
                    .fault
                    .map_or(MotionOutput::Pending, MotionOutput::Fault);
            }
            self.waiting = 0;
            self.cursor = Cursor::Moving;
            while self.future < 2 {
                let Ok(point) = stream.points.try_recv() else {
                    break;
                };
                self.history[2 + self.future] = point;
                self.future += 1;
            }
            if self.future == 1 {
                self.history[3] = self.history[2];
            }
        }
        let speed = stream.ramp.tick(running);
        if speed == 0. {
            self.cursor = Cursor::Stationary;
            return self
                .fault
                .map_or(MotionOutput::Pending, MotionOutput::Fault);
        }
        self.fraction += speed;
        if self.fraction >= 1. && self.future > 0 {
            self.fraction -= 1.;
            self.history.rotate_left(1);
            if let Ok(point) = stream.points.try_recv() {
                self.history[3] = point;
            } else {
                self.history[3] = self.history[2];
                self.future -= 1;
            }
        }
        if self.future == 0 {
            self.fraction = 0.;
            self.cursor = Cursor::Drained;
        }
        let t = self.fraction;
        let commands = &mut self.commands[..context.feedback.len()];
        for (coordinate, axis) in self.ownership.indices().enumerate() {
            let command = &mut commands[axis];
            let [a, b, c, d] = self.history.each_ref().map(|point| point[coordinate]);
            let position = interpolate(a, b, c, d, t);
            command.velocity = (position - command.position) / seconds;
            command.position = position;
        }
        MotionOutput::Command(commands)
    }
}

/**
 * Evaluate the cubic through samples a, b, c and d at grid coordinates
 * -1, 0, 1 and 2. The path cursor t lies between b and c.
 */
fn interpolate(a: f64, b: f64, c: f64, d: f64, t: f64) -> f64 {
    b + t / 6.
        * (2. * (b - a) + 6. * (c - b) - (d - b)
            + t * (3. * (a - b + c - b) + t * (b - a + 3. * (b - c) + d - b)))
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod prepared_tests {
    use super::*;
    use crate::ramp::Ramp;
    use crossbeam_channel::bounded;

    /**
     * Keep the original finite difference until a stationary batch is exchanged.
     */
    #[test]
    fn prepared_clock_uses_command_and_retains_the_stopped_endpoint() {
        let ownership = AxisOwnership::all(1).unwrap();
        let (sender, points) = bounded(1);
        let (done, terminal) = bounded(1);
        let mut point = [0.; MAX_AXES];
        point[0] = 4.;
        sender.send(point).unwrap();
        done.send(Ok(())).unwrap();
        let mut sample = Sample::default();
        sample.command[0].position = 3.;
        sample.feedback[0].position = 2.;
        let mut clock = Clock::new(ownership);
        clock.start_prepared(
            Stream {
                ownership,
                points,
                terminal,
                ramp: Ramp::new(2),
            },
            &sample,
        );
        assert_eq!(clock.history[1][0], 3.);
        clock.prepare(&mut sample, 1, Duration::from_millis(1));
        assert_eq!(sample.command[0].position, 4.);
        assert_eq!(sample.command[0].velocity, 1000.);
        clock.prepare(&mut sample, 1, Duration::from_millis(1));
        assert_eq!(sample.command[0].velocity, 0.);
        sample.feedback[0].position = 4.;
        clock.settle(&sample, 1, 0.001);
        assert_eq!(clock.state, Execution::Completed);
        assert!(clock.source.is_some());
    }
}
