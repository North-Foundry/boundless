//! Opt-in instrumentation for the process I/O performance workload.

use std::sync::{
    OnceLock,
    atomic::{AtomicU64, Ordering},
};

/// Boundaries measured by the process latency benchmark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// A version is committed to the operational handoff.
    Accepted {
        /// Exact committed output version.
        version: u64,
    },
    /// The worker acquires a version for the indicated transfer.
    Acquired {
        /// Exact acquired output version.
        version: u64,
        /// Target HAL exchange ordinal.
        exchange: u64,
    },
    /// A successful transmission acknowledgement becomes observable.
    Acknowledged {
        /// Successfully transmitted output version.
        version: u64,
    },
    /// The registry commit for an acquired input image is about to begin.
    /// The timestamp is captured before the commit and is a lower bound on
    /// operational availability.
    InputCommitStart {
        /// Source HAL exchange ordinal.
        exchange: u64,
        /// Time immediately before the atomic registry commit.
        at: std::time::Instant,
    },
    /// The worker reaches the cutoff for acquiring output updates.
    Cutoff {
        /// Target HAL exchange ordinal.
        exchange: u64,
    },
}

static OBSERVER: OnceLock<fn(Event)> = OnceLock::new();
static CADENCE: AtomicU64 = AtomicU64::new(0);

/// Install one process-wide observer before constructing the controller.
/// The callback must be bounded and nonblocking, including on the worker.
pub fn set_observer(observer: fn(Event)) -> Result<(), fn(Event)> {
    OBSERVER.set(observer)?;
    boundless_state::set_output_observer(|version| record(Event::Accepted { version }))
        .expect("observer");
    Ok(())
}

/// Emit an event to the installed benchmark observer.
pub fn record(event: Event) {
    if let Some(observer) = OBSERVER.get() {
        observer(event);
    }
}

/// Override the report interval in logical cycles. Zero restores the default.
pub fn set_reporting_cadence(cycles: u64) {
    CADENCE.store(cycles, Ordering::Relaxed);
}

/// Apply the benchmark override when the worker determines its report cadence.
pub fn reporting_cadence(default: u64) -> u64 {
    match CADENCE.load(Ordering::Relaxed) {
        0 => default,
        cycles => cycles,
    }
}
