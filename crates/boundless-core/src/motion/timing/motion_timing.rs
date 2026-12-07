use std::time::Duration;

use super::FeedRate;

/// Programs a movement by explicit time or requested trajectory speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MotionTiming {
    Duration(Duration),
    FeedRate(FeedRate),
}

impl From<Duration> for MotionTiming {
    /**
     * Program a movement with an explicit duration.
     */
    fn from(duration: Duration) -> Self {
        Self::Duration(duration)
    }
}

impl From<FeedRate> for MotionTiming {
    /**
     * Program a movement with a validated trajectory feed.
     */
    fn from(feed_rate: FeedRate) -> Self {
        Self::FeedRate(feed_rate)
    }
}
