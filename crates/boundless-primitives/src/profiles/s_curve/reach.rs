use super::{Limits, ProfileError, Scalar, Transition, validate_boundary};

// Allow two ticks for upward representation and binary64 reconciliation.
// Extreme durations still require a successful analytical fit.
const GRID: Scalar = 2.0e-9;

impl Limits {
    /**
     * Bound both endpoints so equal speeds can absorb the time grid by
     * dipping below the common speed. Solve v * reserve_time(v) <= 1.
     * Separate roots avoid overflowing the ratios for very large limits.
     */
    pub(super) fn grid_limit(self) -> Scalar {
        let acceleration = self.acceleration.min(self.deceleration);
        let jerk_cap = self.jerk.sqrt().sqrt() / (32.0 * GRID).sqrt().sqrt();
        let slope_cap = acceleration.cbrt() / (8.0 * GRID).cbrt();
        self.velocity.min(0.5 / GRID).min(jerk_cap).min(slope_cap)
    }

    /**
     * A dip of depth h over spare time t can remove at least ht/2 of area.
     * Two transitions of length t/2 each admit at least the smaller of
     * Jt²/16 and min(A,B)t/4. Reserve enough to remove v * GRID.
     */
    pub(super) fn reserve_time(self, speed: Scalar) -> Scalar {
        let acceleration = self.acceleration.min(self.deceleration);
        (2.0 * GRID)
            .max((32.0 * GRID * speed / self.jerk).cbrt())
            .max((8.0 * GRID * speed / acceleration).sqrt())
    }

    /**
     * Maximize the direct distance from any slower speed in [known, fast].
     * In terms of the gap z, (fast-z/2) time(z) peaks at 2 fast/3 in
     * the triangular regime or fast-A²/(2J) after saturation. This upper
     * envelope decreases with known and increases with fast. The raw
     * distance from known alone lacks the first property.
     */
    fn worst_distance(self, known: Scalar, fast: Scalar, limit: Scalar) -> Scalar {
        let threshold = (limit / self.jerk) * limit;
        let triangular = fast * (2.0 / 3.0);
        let gap = if triangular <= threshold {
            triangular
        } else {
            fast - 0.5 * threshold
        };
        let gap = gap.min(fast - known);
        (fast - 0.5 * gap) * Transition::new(gap, limit, self.jerk).time()
    }

    /**
     * Return the greatest certified binary64 bound. If a coast at the
     * slower endpoint would overshoot, the spare time must exceed the
     * remaining distance divided by fast, so the reserved dip fits.
     * Generation separately validates the actual rounded pair.
     */
    pub(super) fn reachable(self, known: Scalar, limit: Scalar) -> Result<Scalar, ProfileError> {
        let cap = self.grid_limit();
        validate_boundary("propagated speed", known, cap)?;
        if known >= cap {
            return Ok(cap);
        }
        let known = known.abs();
        let fits =
            |fast| self.worst_distance(known, fast, limit) + fast * self.reserve_time(fast) <= 1.0;
        if fits(cap) {
            return Ok(cap);
        }
        let mut lower = known.to_bits();
        let mut upper = cap.to_bits();
        // Ordered nonnegative binary64 encodings give at most 63 halvings.
        while upper - lower > 1 {
            let middle = lower.midpoint(upper);
            if fits(Scalar::from_bits(middle)) {
                lower = middle;
            } else {
                upper = middle;
            }
        }
        Ok(Scalar::from_bits(lower).max(known))
    }
}
