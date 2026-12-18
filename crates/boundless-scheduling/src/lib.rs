//! Pluggable thread scheduling and monotonic deadline waits for cyclic workers.

#![deny(missing_docs, unsafe_op_in_unsafe_fn)]

#[cfg(target_os = "linux")]
mod linux;
#[cfg(target_os = "macos")]
mod macos;
mod realtime;

pub use realtime::{RealtimePolicy, RealtimeScheduler};

use std::time::{Duration, Instant};
use thiserror::Error;

/**
 * An error during worker preparation or a deadline wait.
 */
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum SchedulingError {
    /** The requested scheduling policy is unavailable on this platform. */
    #[error("native real-time scheduling is unsupported on this platform")]
    Unsupported,
    /** A priority or computation budget is outside the supported range. */
    #[error("invalid scheduler settings: {0}")]
    Configuration(&'static str),
    /** A platform call failed with a native error code. */
    #[error("{operation} failed with system code {code}")]
    System {
        /** The operation that failed. */
        operation: &'static str,
        /** Error number in the native API's namespace. */
        code: i32,
    },
    /** A caller-supplied backend reported a failure. */
    #[error("scheduler backend failed: {0}")]
    Backend(&'static str),
}

/**
 * The policy actually installed on the cyclic worker.
 */
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SchedulingStatus {
    /** Stable identifier of the active policy, including for custom backends. */
    pub policy: &'static str,
    /** The native policy error when fallback to portable scheduling was allowed. */
    pub fallback: Option<SchedulingError>,
}

/**
 * Configure one dedicated worker and wait for its monotonic deadlines.
 *
 * A controller moves the backend to the worker before calling either method.
 * Calls are serialized and remain on that thread. Backends can prepare resources
 * in `prepare`. The deadline wait should use bounded work with no heap allocation
 * or logging. The worker's caller decides how to handle failures and overruns.
 */
pub trait CycleScheduler: Send + 'static {
    /**
     * Configure the calling worker for the given cycle period. Called once,
     * before cyclic exchanges. Report the effective policy or a startup error.
     */
    fn prepare(&mut self, period: Duration) -> Result<SchedulingStatus, SchedulingError>;

    /**
     * Wait for a deadline on the same monotonic clock as `Instant::now()`.
     * Return immediately when it has passed. Return failures to the caller.
     */
    fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError>;
}

impl<S: CycleScheduler + ?Sized> CycleScheduler for Box<S> {
    /**
     * Prepare a backend selected at runtime on the calling thread.
     */
    fn prepare(&mut self, period: Duration) -> Result<SchedulingStatus, SchedulingError> {
        (**self).prepare(period)
    }

    /**
     * Forward each deadline to the selected backend.
     */
    fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError> {
        (**self).wait_until(deadline)
    }
}

/**
 * Portable deadline waits using the default scheduler of the calling thread.
 */
#[derive(Clone, Copy, Debug, Default)]
pub struct PortableScheduler;

impl CycleScheduler for PortableScheduler {
    /**
     * Report the portable policy. Leave the thread's priority as inherited.
     */
    fn prepare(&mut self, _period: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "portable",
            fallback: None,
        })
    }

    /**
     * Sleep for the remaining time on the monotonic clock.
     */
    fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError> {
        std::thread::sleep(deadline.saturating_duration_since(Instant::now()));
        Ok(())
    }
}
