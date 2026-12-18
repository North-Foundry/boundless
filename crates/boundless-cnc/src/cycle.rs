//! Cyclic bus ownership, deadline scheduling and sample reporting.

mod path_clock;
pub(crate) mod timing;

use crate::{
    Axis, Bus, CycleScheduler, Error, Execution, ShutdownError, machine::MAX_AXES, producer::Stream,
};
use boundless_hal::{DriveState, Feedback, Setpoint};
use crossbeam_channel::{Receiver, Sender, TryRecvError};
use path_clock::Clock;
use std::time::{Duration, Instant};
use timing::CycleTiming;

/** Fault published when the cyclic worker loses its deadline wait. */
pub(crate) const SCHEDULER_FAULT: &str = "SCHEDULER_FAULT";

/**
 * Own the bus and shut it down when initialization or cyclic execution ends.
 */
pub(crate) struct Owner<B: Bus>(pub B);

impl<B: Bus> Owner<B> {
    /**
     * Initialize stationary drives and seed the first commands from measured positions.
     */
    pub(crate) fn initialize(&mut self, axes: &[Axis], period: Duration) -> Result<Sample, Error> {
        let mut sample = Sample::default();
        let feedback = &mut sample.feedback[..axes.len()];
        self.0.initialize(axes, period, feedback)?;
        for (drive, command) in feedback.iter().zip(&mut sample.command) {
            if drive.state != DriveState::Enabled
                || !drive.position.is_finite()
                || drive.velocity != 0.
            {
                return Err(Error::Configuration);
            }
            command.position = drive.position;
        }
        Ok(sample)
    }
}

impl<B: Bus> Drop for Owner<B> {
    /**
     * Release outputs even if startup or publication fails.
     */
    fn drop(&mut self) {
        self.0.shutdown();
    }
}

/**
 * Commands delivered to the cyclic motion owner.
 */
pub(crate) enum Action {
    /**
     * Begin consuming a generated motion stream.
     */
    Start(Stream),
    /**
     * Decelerate to a resumable hold.
     */
    Pause,
    /**
     * Continue from the held path cursor.
     */
    Resume,
    /**
     * Decelerate and terminate the execution.
     */
    Stop,
}

/**
 * Cyclic commands, feedback and accumulated timing counters.
 */
#[derive(Clone, Copy, Default)]
pub(crate) struct Sample {
    /**
     * Latest drive feedback in machine axis order.
     */
    pub feedback: [Feedback; MAX_AXES],
    /**
     * Current setpoints in machine axis order.
     */
    pub command: [Setpoint; MAX_AXES],
    /**
     * Number of received actions.
     */
    pub sequence: u64,
    /**
     * Number of hardware cycles.
     */
    pub cycles: u64,
    /**
     * Maximum deadline lateness in microseconds.
     */
    pub max_late_us: u64,
    /**
     * Sum of absolute period deviations in nanoseconds.
     */
    pub total_jitter_ns: u64,
    /**
     * Maximum observed cycle interval in microseconds.
     */
    pub max_interval_us: u64,
    /**
     * Number of detected motion underruns.
     */
    pub underruns: u64,
}

/**
 * Snapshot sent from the hardware owner to the controller.
 */
pub(crate) struct Report {
    /**
     * Cyclic commands, feedback and timing counters.
     */
    pub sample: Sample,
    /**
     * Current execution lifecycle state.
     */
    pub state: Execution,
    /**
     * Fault code when execution failed.
     */
    pub fault: Option<&'static str>,
}

/**
 * Admit at most one action and prepare the command for the next exchange.
 * The current exchange must already have been settled and reported.
 */
fn prepare_next(
    clock: &mut Clock,
    sample: &mut Sample,
    actions: &Receiver<Action>,
    closing: &mut bool,
    seconds: f64,
) -> bool {
    let accepted = match actions.try_recv() {
        Ok(action) => {
            sample.sequence += 1;
            clock.apply(action, sample);
            true
        }
        Err(TryRecvError::Disconnected) => {
            *closing = true;
            clock.apply(Action::Stop, sample);
            false
        }
        Err(TryRecvError::Empty) => false,
    };
    clock.advance(sample, seconds);
    accepted
}

/**
 * Send the prepared command at each wake, settle it against the returned
 * feedback and prepare the next command in the remaining time. An action
 * that arrives after preparation is applied to a later exchange.
 *
 * Reports contain only exchanged commands. A lifecycle change is retried
 * with the latest snapshot until the actor can receive it.
 */
#[allow(clippy::too_many_arguments)] // The channels, scheduler and timing observer have separate owners.
pub(crate) fn drive<const OBSERVE_TIMING: bool>(
    mut bus: Owner<impl Bus>,
    mut sample: Sample,
    count: usize,
    period: Duration,
    actions: Receiver<Action>,
    reports: Sender<Report>,
    mut scheduler: impl CycleScheduler,
    mut observe: impl FnMut(CycleTiming),
) -> Result<(), ShutdownError> {
    let mut clock = Clock::new();
    let mut previous_state = clock.state;
    let mut last_exchange = sample;
    let mut closing = false;
    let mut last = Instant::now();
    let mut deadline = last + period;
    let mut changed = false;
    let seconds = period.as_secs_f64();
    let cadence = (0.010 / seconds).ceil() as u64;
    loop {
        let sleep_started = if OBSERVE_TIMING { Instant::now() } else { last };
        let wake_deadline = deadline;
        if let Err(error) = scheduler.wait_until(deadline) {
            drop(bus);
            let _ = reports.send(Report {
                sample: last_exchange,
                state: Execution::Faulted,
                fault: Some(SCHEDULER_FAULT),
            });
            return Err(ShutdownError::Scheduling(error));
        }
        let now = Instant::now();
        let exchange_started = if OBSERVE_TIMING { Instant::now() } else { now };
        let exchanged = bus
            .0
            .cycle(&sample.command[..count], &mut sample.feedback[..count])
            .is_ok();

        let interval = now - last;
        last = now;
        sample.cycles += 1;
        sample.max_late_us = sample
            .max_late_us
            .max(now.saturating_duration_since(deadline).as_micros() as u64);
        sample.total_jitter_ns += interval.abs_diff(period).as_nanos() as u64;
        sample.max_interval_us = sample.max_interval_us.max(interval.as_micros() as u64);
        deadline += period;
        if deadline <= now {
            deadline = now + period;
        }
        if !exchanged
            || sample.feedback[..count].iter().any(|drive| {
                drive.state != DriveState::Enabled
                    || !drive.position.is_finite()
                    || !drive.velocity.is_finite()
            })
        {
            // Failed exchanges may leave partial diagnostic values behind.
            sample.feedback = last_exchange.feedback;
            clock.fail_drive();
        } else {
            clock.settle(&sample, count, seconds);
        }
        if clock.state == Execution::Faulted || closing && !clock.state.active() {
            drop(bus);
            if !closing {
                let _ = reports.send(Report {
                    sample,
                    state: clock.state,
                    fault: clock.fault,
                });
            }
            return clock
                .fault
                .map_or(Ok(()), |code| Err(ShutdownError::Motion(code)));
        }
        changed |= clock.state != previous_state;
        if changed || sample.cycles.is_multiple_of(cadence) {
            changed = reports
                .try_send(Report {
                    sample,
                    state: clock.state,
                    fault: None,
                })
                .is_err();
        }
        last_exchange = sample;
        previous_state = clock.state;
        changed |= prepare_next(&mut clock, &mut sample, &actions, &mut closing, seconds);

        if OBSERVE_TIMING {
            observe(CycleTiming {
                deadline: wake_deadline,
                sleep_started,
                woke: now,
                exchange_started,
                finished: Instant::now(),
            });
        }
    }
}
