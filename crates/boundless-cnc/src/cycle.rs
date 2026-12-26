//! Cyclic bus ownership, deadline scheduling and sample reporting.

mod execution;
pub(crate) mod operations;
pub(crate) mod path_clock;
pub(crate) mod reactive;
#[cfg(test)]
mod reactive_tests;
pub(crate) mod timing;

use crate::{
    Axis, Bus, CycleContext, CycleScheduler, Error, Execution, MotionOutput, MotionSource,
    ShutdownError, machine::MAX_AXES,
};
use boundless_hal::{DriveState, Feedback, Setpoint};
use crossbeam_channel::{Receiver, Sender, TryRecvError};
pub(crate) use execution::{Action, MotionExecution};
use std::time::{Duration, Instant};
use timing::CycleTiming;

pub(crate) const REPORT_CAPACITY: usize = 8;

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
        let mut sample = Sample {
            inputs: crate::ProcessInputs::new(self.0.layout().inputs)?,
            ..Default::default()
        };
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
 * Cyclic commands, feedback and accumulated timing counters.
 */
#[derive(Clone, Default)]
pub(crate) struct Sample {
    /**
     * Latest drive feedback in machine axis order.
     */
    pub feedback: [Feedback; MAX_AXES],
    /**
     * One snapshot shared by all sources for this exchange.
     */
    pub inputs: crate::ProcessInputs,
    pub outputs: crate::ProcessOutputs,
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

impl Sample {
    /**
     * Copy only the reportable fields. The worker exclusively owns the
     * allocated process buffers, including during report backpressure.
     */
    pub(crate) fn snapshot(&self) -> Self {
        Self {
            inputs: Default::default(),
            outputs: Default::default(),
            ..*self
        }
    }

    /**
     * Check that every configured drive has settled at its stationary command.
     */
    fn settled(&self, count: usize) -> bool {
        self.settled_axes(0..count)
    }

    /**
     * Apply the same position and velocity tolerances to the requested slots.
     */
    pub(crate) fn settled_axes(&self, mut axes: impl Iterator<Item = usize>) -> bool {
        axes.all(|axis| {
            let drive = &self.feedback[axis];
            let command = &self.command[axis];
            drive.velocity.abs() <= 1e-8
                && command.velocity == 0.
                && (drive.position - command.position).abs() < 1e-8
        })
    }

    /**
     * Evaluate one tick and copy a complete command in configured axis order.
     * The caller owns lifecycle and hold policy for non-command outcomes.
     */
    #[must_use]
    fn prepare_motion<'a>(
        &mut self,
        source: &'a mut impl MotionSource,
        count: usize,
        period: Duration,
        state: Execution,
    ) -> MotionOutput<'a> {
        let output = source.evaluate(CycleContext {
            period,
            feedback: &self.feedback[..count],
            inputs: &self.inputs,
            state,
        });
        if let MotionOutput::Command(next) = output {
            if next.len() != count {
                return MotionOutput::Fault("AXIS_COUNT");
            }
            self.command[..count].copy_from_slice(next);
        }
        output
    }
}

/**
 * Snapshot sent from the hardware owner to the controller.
 */
pub(crate) struct Report {
    /// Only terminal reports carry a frame, including any failed acquisition.
    pub process: Option<Box<crate::process::Frame>>,
    pub traversals: Option<Box<reactive::observation::Changes>>,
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
fn prepare_next<E: MotionExecution>(
    execution: &mut E,
    sample: &mut Sample,
    actions: &Receiver<Action<E::Start>>,
    closing: &mut bool,
    rejected: &mut Option<Action<E::Start>>,
    count: usize,
    period: Duration,
) -> bool {
    let mut accepted = false;
    if rejected.is_none() {
        match actions.try_recv() {
            Ok(action) => {
                sample.sequence += 1;
                if let Action::Start(input) = &action
                    && !execution.admit(input, sample)
                {
                    // Keep the payload alive while the pair brakes to a fault.
                    *rejected = Some(action);
                } else {
                    execution.apply(action, sample);
                }
                accepted = true;
            }
            Err(TryRecvError::Disconnected) => {
                *closing = true;
                execution.apply(Action::Stop, sample);
            }
            Err(TryRecvError::Empty) => {}
        }
    }
    execution.prepare(sample, count, period);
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
pub(crate) fn drive<const OBSERVE_TIMING: bool, E: MotionExecution>(
    mut bus: Owner<impl Bus>,
    mut sample: Sample,
    count: usize,
    period: Duration,
    mut execution: E,
    actions: Receiver<Action<E::Start>>,
    reports: Sender<Report>,
    mut process: Option<crate::process::Worker>,
    mut scheduler: impl CycleScheduler,
    mut observe: impl FnMut(CycleTiming),
) -> Result<(), ShutdownError> {
    let input_shape = sample.inputs.channels();
    let mut previous_state = execution.status().0;
    let mut last_exchange = sample.snapshot();
    let mut closing = false;
    let mut last = Instant::now();
    let mut deadline = last + period;
    let mut changed = false;
    let seconds = period.as_secs_f64();
    let cadence = (0.010 / seconds).ceil() as u64;
    #[cfg(feature = "process-timing")]
    let cadence = crate::process_timing::reporting_cadence(cadence);
    let mut rejected = None;
    let (state, fault) = loop {
        let sleep_started = if OBSERVE_TIMING { Instant::now() } else { last };
        let wake_deadline = deadline;
        if let Err(error) = scheduler.wait_until(deadline) {
            if let Some(worker) = &mut process {
                worker.close();
            }
            execution.revoke();
            drop(bus);
            // Revoke any streaming publisher before reporting the terminal fault.
            let traversals = execution
                .traversal_publisher()
                .map(|updates| updates.take());
            drop(execution);
            let _ = reports.send(Report {
                traversals,
                process: process.map(crate::process::Worker::finish),
                sample: last_exchange,
                state: Execution::Faulted,
                fault: Some(SCHEDULER_FAULT),
            });
            return Err(ShutdownError::Scheduling(error));
        }
        let now = Instant::now();
        // Exchange N sends the previously prepared motion with fresh outputs. Its feedback and
        // process image are evaluated together to prepare exchange N + 1.
        let exchange = sample.cycles + 1;
        sample.inputs.begin(exchange);
        if let Some(worker) = &mut process {
            worker.prepare(&mut sample.outputs, exchange);
        }
        let exchange_started = if OBSERVE_TIMING { Instant::now() } else { now };
        let result = bus.0.exchange(
            &sample.command[..count],
            &sample.outputs,
            &mut sample.feedback[..count],
            &mut sample.inputs,
        );

        let interval = now - last;
        last = now;
        sample.cycles = exchange;
        sample.max_late_us = sample
            .max_late_us
            .max(now.saturating_duration_since(deadline).as_micros() as u64);
        sample.total_jitter_ns += interval.abs_diff(period).as_nanos() as u64;
        sample.max_interval_us = sample.max_interval_us.max(interval.as_micros() as u64);
        deadline += period;
        if deadline <= now {
            deadline = now + period;
        }
        let (state, fault) = if result.is_err()
            || sample.inputs.channels() != input_shape
            || sample.feedback[..count].iter().any(|drive| {
                drive.state != DriveState::Enabled
                    || !drive.position.is_finite()
                    || !drive.velocity.is_finite()
            }) {
            // Failed exchanges may leave partial diagnostic values behind.
            sample.feedback = last_exchange.feedback;
            (Execution::Faulted, Some("DRIVE_FAULT"))
        } else {
            if sample.inputs.exchange() != exchange {
                sample.inputs.begin(exchange);
            }
            if let Some(worker) = &mut process {
                worker.confirm(exchange);
            }
            execution.settle(&sample, count, seconds);
            if let Some(worker) = &mut process
                && !worker.observe(&sample.inputs)
            {
                (Execution::Faulted, Some("PROCESS_PUBLICATION"))
            } else {
                execution.status()
            }
        };
        if state == Execution::Faulted || closing && !state.active() {
            break (state, fault);
        }
        changed |= state != previous_state;
        if changed || sample.cycles.is_multiple_of(cadence) {
            let traversals = execution
                .traversal_publisher()
                .map(|updates| updates.take());
            changed = match reports.try_send(Report {
                process: None,
                sample: sample.snapshot(),
                state,
                fault: None,
                traversals,
            }) {
                Ok(()) => false,
                Err(error) => {
                    let unsent = error.into_inner();
                    if let Some(changes) = unsent.traversals {
                        execution.traversal_publisher().unwrap().restore(changes);
                    }
                    true
                }
            };
        }
        last_exchange = sample.snapshot();
        previous_state = state;
        changed |= prepare_next(
            &mut execution,
            &mut sample,
            &actions,
            &mut closing,
            &mut rejected,
            count,
            period,
        );
        // A terminal preparation failure leaves no safe next exchange.
        // Report only the last exchanged command and the accepted sequence.
        if let (Execution::Faulted, fault) = execution.status() {
            sample.command = last_exchange.command;
            break (Execution::Faulted, fault);
        }

        if OBSERVE_TIMING {
            observe(CycleTiming {
                deadline: wake_deadline,
                sleep_started,
                woke: now,
                exchange_started,
                finished: Instant::now(),
            });
        }
    };
    if let Some(worker) = &mut process {
        worker.close();
    }
    execution.revoke();
    drop(bus);
    drop(rejected);
    let traversals = execution
        .traversal_publisher()
        .map(|updates| updates.take());
    drop(execution);
    if !closing {
        let _ = reports.send(Report {
            process: process.map(crate::process::Worker::finish),
            traversals,
            sample: sample.snapshot(),
            state,
            fault,
        });
    }
    fault.map_or(Ok(()), |code| Err(ShutdownError::Motion(code)))
}
