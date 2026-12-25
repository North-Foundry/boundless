//! Run the planner off the cyclic thread and hand off buffered positions.

use crate::{
    AxisOwnership, Error, Limits, Prepared,
    machine::MAX_AXES,
    ramp::{Ramp, ramp_width},
};
use boundless_runtime::RuntimeError;
use crossbeam_channel::{Receiver, bounded};
use std::{
    sync::{
        Arc,
        atomic::{AtomicU8, Ordering},
    },
    thread,
    time::Duration,
};

mod finite;

/**
 * One compact path sample. Its used prefix follows `Stream::ownership.indices()`.
 */
pub(crate) type Positions = [f64; MAX_AXES];
/**
 * Generation is enabled.
 */
const RUN: u8 = 0;
/**
 * Generation is suspended until resumed.
 */
const HOLD: u8 = 1;
/**
 * Generation should terminate.
 */
const CANCEL: u8 = 2;

/**
 * A level-triggered gate cannot lose a resume while the producer is blocked.
 */
pub(crate) struct Producer(Arc<AtomicU8>, Option<thread::JoinHandle<()>>);

/**
 * Buffered path samples and completion status consumed by the cyclic owner.
 */
pub(crate) struct Stream {
    /**
     * Mapping from compact coordinates to the complete machine batch.
     */
    pub ownership: AxisOwnership,
    /**
     * Receiver for logical path samples.
     */
    pub points: Receiver<Positions>,
    /**
     * Final producer status, sent after all samples are queued.
     */
    pub terminal: Receiver<Result<(), &'static str>>,
    /**
     * Path clock rate filter used for holds and stops.
     */
    pub ramp: Ramp,
}

/**
 * Reserve identical path-clock braking headroom for streamed and fully
 * prebuffered planned motion.
 */
fn planning_limits(mut limits: Limits) -> Limits {
    limits.acceleration *= 0.5;
    limits.jerk *= 0.25;
    limits
}

impl Drop for Producer {
    /**
     * Cancel even modal-only input when the actor retires the execution.
     */
    fn drop(&mut self) {
        self.0.store(CANCEL, Ordering::Release);
    }
}

impl Producer {
    /** Called only by the actor after disconnecting the stream or worker. */
    pub(crate) fn cancel_and_join(mut self) -> Result<(), Error> {
        self.0.store(CANCEL, Ordering::Release);
        if let Some(worker) = self.1.take() {
            worker.join().map_err(|_| Error::Unavailable)?;
        }
        Ok(())
    }

    /**
     * Set the generation gate to hold or run. The planner polls a held gate
     * every millisecond; a blocked send must finish before it can poll again.
     * The cyclic owner handles braking independently.
     */
    pub fn hold(&self, held: bool) {
        self.0
            .store(if held { HOLD } else { RUN }, Ordering::Release)
    }

    /**
     * Start the planner with reduced acceleration and jerk limits to leave
     * headroom for changes in path-clock speed. Only the producer can block
     * on a full sample channel. Return an error if setup or thread creation fails.
     */
    pub fn start(
        program: &Prepared,
        initial: Vec<f64>,
        limits: Limits,
        ownership: AxisOwnership,
    ) -> Result<(Self, Stream), Error> {
        let dimensions = ownership.indices().count();
        if program.axis_count() != dimensions || initial.len() != dimensions {
            return Err(Error::Configuration);
        }
        let program = Arc::clone(&program.program);
        let width = ramp_width(limits)?;
        let (sender, points) = bounded(2 * width + 256);
        let (done, terminal) = bounded(1);
        let mut control = Self(Arc::new(AtomicU8::new(RUN)), None);
        let gate = control.0.clone();
        let limits = planning_limits(limits);
        let worker = thread::Builder::new()
            .name("planner".into())
            .spawn(move || {
                let mut invalid_dimension = false;
                let result = boundless_runtime::run_controlled(
                    program,
                    &initial,
                    limits,
                    || loop {
                        match gate.load(Ordering::Acquire) {
                            RUN => return true,
                            HOLD => thread::sleep(Duration::from_millis(1)),
                            _ => return false,
                        }
                    },
                    |positions| {
                        if positions.len() != dimensions {
                            invalid_dimension = true;
                            return false;
                        }
                        let mut point = [0.; MAX_AXES];
                        point[..positions.len()].copy_from_slice(positions);
                        sender.send(point).is_ok()
                    },
                );
                let status = match result {
                    Ok(()) if invalid_dimension => Err("AXIS_COUNT"),
                    Ok(()) => Ok(()),
                    Err(RuntimeError::Diagnostic(diagnostic)) => {
                        tracing::warn!(
                            code = diagnostic.code,
                            line = diagnostic.line,
                            "runtime instruction failed"
                        );
                        Err(diagnostic.code)
                    }
                    Err(error) => {
                        tracing::warn!(%error,"motion producer failed");
                        Err("RUNTIME_FAULT")
                    }
                };
                let _ = done.send(status);
            })
            .map_err(|_| Error::Unavailable)?;
        control.1 = Some(worker);
        Ok((
            control,
            Stream {
                ownership,
                points,
                terminal,
                ramp: Ramp::new(width),
            },
        ))
    }
}

#[cfg(test)]
mod teardown;
#[cfg(test)]
mod tests;
