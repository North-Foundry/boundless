use std::time::Duration;

use super::{ProfileError, ProfileSample};

/**
 * A finite forward temporal progression of normalized path parameter.
 *
 * A valid finite forward profile provides:
 *
 * 1. A strictly positive duration.
 * 2. A duration that remains immutable after construction.
 * 3. Deterministic sampling.
 * 4. Identical results for identical elapsed times.
 * 5. No dependence on wall-clock time.
 * 6. Finite normalized progression.
 * 7. Progress within [0, 1].
 * 8. Exact zero initial progression.
 * 9. Exact one final progression.
 * 10. Non-decreasing progression.
 * 11. Mathematically consistent derivatives whenever supplied.
 * 12. Finite derivatives whenever supplied.
 *
 * Precomputed coefficients and internal caches are permitted when they do not
 * change observable sampling behavior. Sampling order and independent calls
 * at arbitrary valid elapsed times must not affect the mathematical result.
 *
 * An absent derivative means unavailable or mathematically undefined. An
 * absent derivative is never interpreted as zero. For this finite forward
 * abstraction, an available normalized velocity must be nonnegative. This
 * restriction applies only to normalized temporal progression; physical axis
 * velocity may still be negative, and reverse cursors and adaptive primitives
 * remain unrestricted.
 *
 * The endpoints and local sample invariants are validated at composition and
 * during execution. Sampling a finite number of points does not prove global
 * monotonicity, derivative consistency, constraint satisfaction, or physical
 * safety; those remain obligations of the implementation.
 */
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
     * Report an explicit guarantee that normalized progress equals elapsed
     * time divided by duration throughout the whole movement.
     *
     * Returning true must not merely indicate approximate uniformity. Custom
     * profiles default to false so constant-velocity diagnostics are never
     * invented. When true and a velocity derivative is available, uniform
     * diagnostics are calculated from the immutable duration rather than by
     * multiplying a rounded normalized derivative.
     */
    fn has_uniform_progress(&self) -> bool {
        false
    }
}
