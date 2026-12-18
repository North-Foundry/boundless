//! Monotonic boundaries for an observed cyclic exchange.

use std::time::Instant;

/**
 * Timing of one completed exchange and its surrounding controller work.
 *
 * All timestamps use the same monotonic clock. The deadline is the one
 * requested by this iteration, including any rescheduling after earlier
 * overruns. Elapsed work can include time spent preempted by the OS.
 */
#[derive(Clone, Copy, Debug)]
pub struct CycleTiming {
    /** Requested wake deadline. */
    pub deadline: Instant,
    /** Time immediately before calculating how long to sleep. */
    pub sleep_started: Instant,
    /** Time immediately after sleep returned. */
    pub woke: Instant,
    /** Time just before calling the bus. */
    pub exchange_started: Instant,
    /** Time after feedback handling, attempted publication and preparation of the next setpoint. */
    pub finished: Instant,
}
