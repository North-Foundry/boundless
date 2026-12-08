use std::time::Duration;

use super::{ProfileError, ProfileSample};

/// A finite temporal progression of normalized path parameter over time.
///
/// Profiles describe progression over time. They carry no axis identity,
/// geometry, or physical feed-rate semantics, and they never consult a clock.
pub trait MotionProfile {
    /**
     * Return the positive finite duration of the progression.
     */
    fn duration(&self) -> Duration;

    /**
     * Sample normalized progress and available derivatives at explicit elapsed
     * time in [zero, duration]. Reject times beyond the duration.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError>;

    /**
     * Report whether every interior sample advances uniformly, meaning that
     * normalized progress equals elapsed time divided by duration. Custom
     * profiles default to false so constant-velocity diagnostics are never
     * invented.
     */
    fn has_uniform_progress(&self) -> bool {
        false
    }
}
