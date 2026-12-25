use std::time::Duration;

use boundless_sdk::{StreamingPolicy, WindowStatus};

/// Fit and publish after collecting this many new blocks.
#[derive(Clone, Copy, Debug)]
pub struct FixedWindow {
    pub blocks: usize,
}

impl StreamingPolicy for FixedWindow {
    /**
     * A zero threshold requests immediate service.
     */
    fn publish(&self, status: WindowStatus) -> bool {
        status.unpublished >= self.blocks
    }
}

/// Refill near the commitment horizon or when accumulated new travel
/// can supply a full horizon. Durations never bypass the stopping check.
#[derive(Clone, Copy, Debug)]
pub struct AdaptiveWindow {
    pub target_horizon: Duration,
    pub commit_horizon: Duration,
}

impl StreamingPolicy for AdaptiveWindow {
    /**
     * Start promptly, then coalesce input while sufficient motion is ready.
     */
    fn publish(&self, status: WindowStatus) -> bool {
        let published = status.buffered.saturating_sub(status.unpublished);
        status.remaining <= self.commit_horizon
            || (status.buffered == status.capacity && status.unpublished >= published)
            || (status.remaining < self.target_horizon
                && (status.certified_prefix > published.saturating_sub(status.committed)
                    || status.additional_seconds + self.commit_horizon.as_secs_f64()
                        >= self.target_horizon.as_secs_f64()))
    }

    /**
     * Keep the near future immutable across later refills.
     */
    fn commit_horizon(&self, _status: WindowStatus) -> Duration {
        self.commit_horizon
    }
}
