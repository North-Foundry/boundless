//! Native scheduling selection and explicit fallback behavior.

use std::time::{Duration, Instant};

#[cfg(target_os = "linux")]
use super::linux::Platform;
#[cfg(target_os = "macos")]
use super::macos::Platform;
use super::{CycleScheduler, PortableScheduler, SchedulingError, SchedulingStatus};

/**
 * Decide what to do when native real-time setup fails.
 */
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RealtimePolicy {
    /** Continue with portable scheduling and report why native setup failed. */
    BestEffort,
    /** Fail startup if the native scheduler cannot be configured. */
    Required,
}

/**
 * Native scheduler for the calling cyclic worker.
 *
 * macOS requests Mach soft real-time scheduling. Linux requests FIFO priority.
 * Successfully setting either policy describes the worker's configuration.
 * Deadline performance is measured on the target machine.
 */
pub struct RealtimeScheduler {
    policy: RealtimePolicy,
    priority: u8,
    budget: Duration,
    #[cfg(any(target_os = "linux", target_os = "macos"))]
    platform: Option<Platform>,
}

impl RealtimeScheduler {
    /**
     * Specify the setup policy, Linux FIFO priority and Mach computation budget.
     *
     * On preparation, priority must be in 1–99 and the budget must be positive
     * and shorter than the cycle. FIFO does not enforce the computation budget.
     */
    pub fn new(policy: RealtimePolicy, priority: u8, budget: Duration) -> Self {
        Self {
            policy,
            priority,
            budget,
            #[cfg(any(target_os = "linux", target_os = "macos"))]
            platform: None,
        }
    }

    /**
     * Request the operating system policy and retain its deadline clock.
     */
    #[cfg(any(target_os = "linux", target_os = "macos"))]
    fn prepare_native(&mut self, period: Duration) -> Result<&'static str, SchedulingError> {
        self.platform = Some(Platform::start(period, self.budget, self.priority)?);
        #[cfg(target_os = "linux")]
        return Ok("linux_fifo");
        #[cfg(target_os = "macos")]
        return Ok("macos_time_constraint");
    }

    /**
     * Report that a native policy is unavailable on this target.
     */
    #[cfg(not(any(target_os = "linux", target_os = "macos")))]
    fn prepare_native(&mut self, _period: Duration) -> Result<&'static str, SchedulingError> {
        Err(SchedulingError::Unsupported)
    }
}

impl CycleScheduler for RealtimeScheduler {
    /**
     * Validate the settings and apply the requested policy on this worker.
     */
    fn prepare(&mut self, period: Duration) -> Result<SchedulingStatus, SchedulingError> {
        if !(1..=99).contains(&self.priority) {
            return Err(SchedulingError::Configuration(
                "FIFO priority must be within 1–99",
            ));
        }
        if self.budget.is_zero() || self.budget >= period {
            return Err(SchedulingError::Configuration(
                "computation budget must be positive and shorter than the cycle",
            ));
        }
        match self.prepare_native(period) {
            Ok(policy) => Ok(SchedulingStatus {
                policy,
                fallback: None,
            }),
            Err(error) if self.policy == RealtimePolicy::BestEffort => Ok(SchedulingStatus {
                policy: "portable",
                fallback: Some(error),
            }),
            Err(error) => Err(error),
        }
    }

    /**
     * Wait on the native clock when available, otherwise use the portable
     * backend. Runtime wait errors are delivered to the worker's owner.
     */
    fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError> {
        #[cfg(any(target_os = "linux", target_os = "macos"))]
        if let Some(platform) = &mut self.platform {
            return platform.wait_until(deadline);
        }
        PortableScheduler.wait_until(deadline)
    }
}
