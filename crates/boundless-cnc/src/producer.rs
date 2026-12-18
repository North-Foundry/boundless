//! Run the planner off the cyclic thread and hand off buffered positions.

use crate::{
    Error, Limits,
    machine::MAX_AXES,
    ramp::{Ramp, ramp_width},
};
use boundless_runtime::{Program, RuntimeError};
use crossbeam_channel::{Receiver, bounded};
use std::{
    sync::{
        Arc,
        atomic::{AtomicU8, Ordering},
    },
    thread,
    time::Duration,
};

/**
 * One logical path sample in machine axis order.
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
pub(crate) struct Producer(Arc<AtomicU8>);

/**
 * Buffered path samples and completion status consumed by the cyclic owner.
 */
pub(crate) struct Stream {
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

impl Drop for Producer {
    /**
     * Cancel even modal-only input when the actor retires the execution.
     */
    fn drop(&mut self) {
        self.0.store(CANCEL, Ordering::Release);
    }
}

impl Producer {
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
        program: Arc<Program>,
        initial: Vec<f64>,
        mut limits: Limits,
    ) -> Result<(Self, Stream), Error> {
        let width = ramp_width(limits)?;
        let (sender, points) = bounded(2 * width + 256);
        let (done, terminal) = bounded(1);
        let control = Self(Arc::new(AtomicU8::new(RUN)));
        let gate = control.0.clone();
        limits.acceleration *= 0.5;
        limits.jerk *= 0.25;
        thread::Builder::new()
            .name("planner".into())
            .spawn(move || {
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
                        let mut point = [0.; MAX_AXES];
                        point[..positions.len()].copy_from_slice(positions);
                        sender.send(point).is_ok()
                    },
                );
                let status = match result {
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
        Ok((
            control,
            Stream {
                points,
                terminal,
                ramp: Ramp::new(width),
            },
        ))
    }
}
