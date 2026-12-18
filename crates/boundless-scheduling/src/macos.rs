//! Mach soft real-time scheduling for a dedicated worker.

use std::time::{Duration, Instant};

use super::SchedulingError;

// These time interfaces use the layouts from <mach/mach_time.h>.
#[repr(C)]
struct TimebaseInfo {
    numerator: u32,
    denominator: u32,
}

unsafe extern "C" {
    fn mach_timebase_info(info: *mut TimebaseInfo) -> i32;
    fn mach_absolute_time() -> u64;
    fn mach_wait_until(deadline: u64) -> i32;
}

/**
 * Mach scheduling and clock conversion state for the calling thread.
 */
pub(super) struct Platform {
    timebase: TimebaseInfo,
}

impl Platform {
    /**
     * Set the calling thread's soft real-time policy. Period and budget must
     * be positive, and the budget must fit within the period in Mach ticks.
     * Mach does not use the portable priority value.
     */
    pub(super) fn start(
        period: Duration,
        budget: Duration,
        _priority: u8,
    ) -> Result<Self, SchedulingError> {
        let mut timebase = TimebaseInfo {
            numerator: 0,
            denominator: 0,
        };
        // SAFETY: the pointer refers to a writable Mach timebase structure.
        let result = unsafe { mach_timebase_info(&mut timebase) };
        if result != 0 {
            return Err(SchedulingError::System {
                operation: "mach_timebase_info",
                code: result,
            });
        }
        if timebase.numerator == 0 || timebase.denominator == 0 || budget > period {
            return Err(invalid_input());
        }

        let period_ticks = timebase.ticks(period, false)?;
        let budget_ticks = timebase.ticks(budget, true)?;
        let period_ticks = u32::try_from(period_ticks).map_err(|_| invalid_input())?;
        let budget_ticks = u32::try_from(budget_ticks).map_err(|_| invalid_input())?;
        if budget_ticks == 0 || budget_ticks > period_ticks {
            return Err(invalid_input());
        }
        let mut policy = libc::thread_time_constraint_policy {
            period: period_ticks,
            computation: budget_ticks,
            constraint: period_ticks,
            preemptible: 1,
        };
        // SAFETY: pthread_self identifies this worker and pthread_mach_thread_np
        // supplies a borrowed Mach port. policy has the libc-defined layout.
        let result = unsafe {
            let thread = libc::pthread_mach_thread_np(libc::pthread_self());
            libc::thread_policy_set(
                thread,
                libc::THREAD_TIME_CONSTRAINT_POLICY as libc::thread_policy_flavor_t,
                (&mut policy as *mut libc::thread_time_constraint_policy).cast(),
                libc::THREAD_TIME_CONSTRAINT_POLICY_COUNT,
            )
        };
        if result != 0 {
            return Err(SchedulingError::System {
                operation: "thread_policy_set",
                code: result,
            });
        }
        Ok(Self { timebase })
    }

    /**
     * Wait for a monotonic deadline. Native errors, including interruption,
     * are returned immediately so a failing wait cannot spin indefinitely.
     */
    pub(super) fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError> {
        let now = Instant::now();
        if deadline <= now {
            return Ok(());
        }
        // SAFETY: mach_absolute_time has no arguments or memory preconditions.
        // Sample after Instant so clock sampling cannot shorten the wait.
        let native_now = unsafe { mach_absolute_time() };
        let ticks = self.timebase.ticks(deadline.duration_since(now), true)?;
        let ticks = u64::try_from(ticks).map_err(|_| invalid_input())?;
        let native_deadline = native_now.checked_add(ticks).ok_or_else(invalid_input)?;
        // SAFETY: the deadline is an absolute Mach clock value.
        let result = unsafe { mach_wait_until(native_deadline) };
        if result != 0 {
            return Err(SchedulingError::System {
                operation: "mach_wait_until",
                code: result,
            });
        }
        Ok(())
    }
}

impl TimebaseInfo {
    /**
     * Convert nanoseconds to Mach ticks, rounding upward when requested.
     * The timebase is validated at startup and intermediate arithmetic uses
     * 128 bits to accommodate the full Duration range.
     */
    fn ticks(&self, duration: Duration, round_up: bool) -> Result<u128, SchedulingError> {
        let scaled = duration
            .as_nanos()
            .checked_mul(u128::from(self.denominator))
            .ok_or_else(invalid_input)?;
        let divisor = u128::from(self.numerator);
        let ticks = scaled / divisor;
        Ok(ticks + u128::from(round_up && scaled % divisor != 0))
    }
}

/**
 * Report a duration that cannot be represented by the native policy or clock.
 */
fn invalid_input() -> SchedulingError {
    SchedulingError::System {
        operation: "mach time conversion",
        code: libc::EINVAL,
    }
}
