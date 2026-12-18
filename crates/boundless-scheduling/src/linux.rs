use std::time::{Duration, Instant};

use super::SchedulingError;

/**
 * Linux scheduling backend for the calling worker thread.
 *
 * FIFO scheduling does not establish that the kernel uses PREEMPT_RT.
 */
pub(super) struct Platform;

impl Platform {
    /**
     * Apply FIFO scheduling to the calling thread. Period and budget are managed
     * by the portable scheduler; FIFO itself does not enforce either value.
     */
    pub(super) fn start(
        _period: Duration,
        _budget: Duration,
        priority: u8,
    ) -> Result<Self, SchedulingError> {
        let parameters = libc::sched_param {
            sched_priority: i32::from(priority),
        };
        // SAFETY: The pointer refers to a live, initialized sched_param. A zero
        // thread ID selects the calling thread on Linux.
        let result = unsafe { libc::sched_setscheduler(0, libc::SCHED_FIFO, &parameters) };
        if result == -1 {
            return Err(system_error("sched_setscheduler"));
        }
        Ok(Self)
    }

    /**
     * Sleep until an absolute monotonic deadline, retrying interruptions.
     * An already elapsed deadline returns immediately.
     */
    pub(super) fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError> {
        // Sample Instant first so delays between samples cannot shorten sleep.
        let Some(remaining) = deadline.checked_duration_since(Instant::now()) else {
            return Ok(());
        };
        let mut monotonic_time = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        // SAFETY: monotonic_time points to writable, initialized storage for
        // clock_gettime to populate.
        let result = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut monotonic_time) };
        if result == -1 {
            return Err(system_error("clock_gettime"));
        }

        // Instant has no public epoch. Translate using the adjacent monotonic
        // sample; time between samples can make the wakeup slightly late.
        let sleep_deadline = absolute_deadline(monotonic_time, remaining)?;
        loop {
            // SAFETY: sleep_deadline is a valid timespec that remains alive
            // throughout the call. TIMER_ABSTIME needs no remainder pointer.
            let result = unsafe {
                libc::clock_nanosleep(
                    libc::CLOCK_MONOTONIC,
                    libc::TIMER_ABSTIME,
                    &sleep_deadline,
                    std::ptr::null_mut(),
                )
            };
            match result {
                0 => return Ok(()),
                libc::EINTR => continue,
                code => {
                    return Err(SchedulingError::System {
                        operation: "clock_nanosleep",
                        code,
                    });
                }
            }
        }
    }
}

/**
 * Add a duration to a monotonic timestamp, rejecting time_t overflow.
 */
fn absolute_deadline(
    timestamp: libc::timespec,
    duration: Duration,
) -> Result<libc::timespec, SchedulingError> {
    const NANOS_PER_SECOND: i128 = 1_000_000_000;
    let nanoseconds = i128::from(timestamp.tv_nsec) + i128::from(duration.subsec_nanos());
    let seconds = i128::from(timestamp.tv_sec)
        + i128::from(duration.as_secs())
        + nanoseconds / NANOS_PER_SECOND;
    let tv_sec = libc::time_t::try_from(seconds).map_err(|_| SchedulingError::System {
        operation: "clock_nanosleep deadline",
        code: libc::EOVERFLOW,
    })?;
    Ok(libc::timespec {
        tv_sec,
        tv_nsec: (nanoseconds % NANOS_PER_SECOND) as libc::c_long,
    })
}

/**
 * Capture errno immediately after a libc call that reports failure as -1.
 */
fn system_error(operation: &'static str) -> SchedulingError {
    SchedulingError::System {
        operation,
        code: std::io::Error::last_os_error()
            .raw_os_error()
            .unwrap_or(libc::EIO),
    }
}
