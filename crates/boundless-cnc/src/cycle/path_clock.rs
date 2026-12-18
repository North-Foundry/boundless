//! Logical path advancement, feed holds and feedback settling.

use super::{Action, Sample};
use crate::{
    Execution,
    machine::MAX_AXES,
    producer::{Positions, Stream},
};
use crossbeam_channel::TryRecvError;

/**
 * Path clock and interpolation state owned by the cyclic hardware loop.
 */
pub(super) struct Clock {
    /**
     * Stream supplying logical path samples.
     */
    source: Option<Stream>,
    /**
     * Observed producer completion or failure.
     */
    terminal: Option<Result<(), &'static str>>,
    /**
     * Four samples used for cubic interpolation.
     */
    history: [Positions; 4],
    /**
     * Number of buffered samples ahead of the cursor.
     */
    future: usize,
    /**
     * Fractional progress through the current sample interval.
     */
    fraction: f64,
    /**
     * Whether the path clock is advancing or braking.
     */
    moving: bool,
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
    pub(super) state: Execution,
    /**
     * Latched fault code, if any.
     */
    pub(super) fault: Option<&'static str>,
}

impl Clock {
    /**
     * Create an idle clock with no attached path.
     */
    pub(super) fn new() -> Self {
        Self {
            source: None,
            terminal: None,
            history: [[0.; MAX_AXES]; 4],
            future: 0,
            fraction: 0.,
            moving: false,
            waiting: 0,
            settling: 0,
            state: Execution::Empty,
            fault: None,
        }
    }

    /**
     * Apply a lifecycle command when permitted by the current state.
     * Preserve the fractional cursor across feed holds.
     */
    pub(super) fn apply(&mut self, action: Action, sample: &Sample) {
        match action {
            Action::Start(source) if !self.state.active() && self.fault.is_none() => {
                *self = Self::new();
                self.history = [sample.feedback.map(|drive| drive.position); 4];
                self.source = Some(source);
                self.state = Execution::Running;
            }
            Action::Pause if self.state == Execution::Running => self.state = Execution::Pausing,
            Action::Resume if self.state == Execution::Paused => self.state = Execution::Running,
            Action::Stop if self.state.active() => self.state = Execution::Stopping,
            _ => {}
        }
    }

    /**
     * Keep sufficient buffered path for a controlled stop even if generation
     * stalls. A successful terminal message follows every enqueued point.
     */
    pub(super) fn advance(&mut self, sample: &mut Sample, seconds: f64) {
        for command in &mut sample.command {
            command.velocity = 0.;
        }
        let Some(stream) = &mut self.source else {
            return;
        };
        if self.state == Execution::Paused {
            return;
        }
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
                self.fault = Some(code);
            } else if self.terminal.is_none() && self.state == Execution::Running {
                if !self.moving && available < stream.ramp.reserve() + 64 {
                    self.waiting += 1;
                    if self.waiting as f64 * seconds < 5. {
                        return;
                    }
                    self.fault = Some("PLANNER_TIMEOUT");
                } else if available < stream.ramp.reserve() {
                    sample.underruns += 1;
                    self.fault = Some("MOTION_UNDERRUN");
                }
            }
        }
        if self.fault.is_some() {
            self.state = Execution::Stopping;
        }
        if !self.moving {
            if self.state != Execution::Running {
                return;
            }
            self.waiting = 0;
            self.moving = true;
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
        let speed = stream.ramp.tick(self.state == Execution::Running);
        if speed == 0. {
            self.moving = false;
            return;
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
            self.moving = false;
            self.source = None;
        }
        let t = self.fraction;
        for (i, command) in sample.command.iter_mut().enumerate() {
            let [a, b, c, d] = self.history.each_ref().map(|point| point[i]);
            let position = interpolate(a, b, c, d, t);
            command.velocity = (position - command.position) / seconds;
            command.position = position;
        }
    }

    /**
     * Latch a drive fault and discard the path because exchanges cannot continue.
     */
    pub(super) fn fail_drive(&mut self) {
        self.state = Execution::Faulted;
        self.fault = Some("DRIVE_FAULT");
        self.source = None;
    }

    /**
     * Do not acknowledge motion until feedback settles. Bound the wait
     * independently from time spent advancing the path or prebuffering.
     */
    pub(super) fn settle(&mut self, sample: &Sample, count: usize, seconds: f64) {
        if self.moving
            || !(matches!(self.state, Execution::Pausing | Execution::Stopping)
                || self.state == Execution::Running && self.source.is_none())
        {
            self.settling = 0;
            return;
        }
        if !sample.feedback[..count]
            .iter()
            .zip(&sample.command)
            .all(|(drive, command)| {
                drive.velocity.abs() <= 1e-8
                    && command.velocity == 0.
                    && (drive.position - command.position).abs() < 1e-8
            })
        {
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
            self.source = None;
        }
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
