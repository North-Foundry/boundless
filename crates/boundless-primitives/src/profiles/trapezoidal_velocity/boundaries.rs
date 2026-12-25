use super::*;

#[cfg(test)]
mod tests;

const ROUNDING: Scalar = 16.0 * Scalar::EPSILON;
const INFEASIBLE: ProfileError = ProfileError::InfeasibleProfile {
    reason: "boundary velocities cannot cover unit distance at the represented duration",
};

impl TrapezoidalVelocityProfile {
    /**
     * Fit a unit-distance profile with pinned normalized entry and exit speeds.
     * The minimum continuous duration is rounded up to whole nanoseconds.
     * A plateau between two ramps fits that duration without changing either
     * boundary speed. Return an error if the rounded duration is infeasible.
     */
    pub fn with_boundaries(
        max_velocity: Scalar,
        max_acceleration: Scalar,
        max_deceleration: Scalar,
        entry: Scalar,
        exit: Scalar,
    ) -> Result<Self, ProfileError> {
        if entry == 0.0 && exit == 0.0 {
            return Self::new(max_velocity, max_acceleration, max_deceleration);
        }
        validate_limits(max_velocity, max_acceleration, max_deceleration)?;
        validate_boundary("entry", entry, max_velocity)?;
        validate_boundary("exit", exit, max_velocity)?;

        let limits = RampLimits {
            acceleration: max_acceleration,
            deceleration: max_deceleration,
        };
        let high = entry.max(exit);
        let low = entry.min(exit);
        let cap = max_velocity.max(high);
        let direct_time = limits.ramp_time(entry, exit);
        let direct_distance = entry.midpoint(exit) * direct_time;
        if !direct_distance.is_finite() || direct_distance > 1.0 + ROUNDING {
            return Err(INFEASIBLE);
        }

        // Raising the peak by d above the larger boundary adds time d/A + d/B
        // and covers that time at the mean of the larger boundary and the peak.
        let min_slope = max_acceleration.min(max_deceleration);
        let slope_ratio = min_slope / max_acceleration.max(max_deceleration);
        let remaining_distance = (1.0 - direct_distance).max(0.0);
        let cap_rise = cap - high;
        let cap_time = (cap_rise / min_slope) * (1.0 + slope_ratio);
        let cap_distance = cap.midpoint(high) * cap_time;
        let raw_time = if cap_distance <= remaining_distance {
            direct_time + cap_time + (remaining_distance - cap_distance) / cap
        } else {
            // Recover the extra ramp time from its area to avoid subtracting
            // nearly equal peak and boundary velocities.
            let increment =
                min_slope.sqrt() * (2.0 * remaining_distance / (1.0 + slope_ratio)).sqrt();
            let peak = high.hypot(increment);
            direct_time + remaining_distance / high.midpoint(peak)
        };
        let (duration, _) = conservative_duration(raw_time)?;
        let seconds = duration.as_secs_f64();

        // The extra time after a direct ramp bounds how much the plateau can
        // rise above both boundaries or dip below them.
        let excursion = ((seconds - direct_time).max(0.0) / (1.0 + slope_ratio)) * min_slope;
        let minimum = (low - excursion).max(0.0).abs();
        // Every phase has mean velocity at least half the plateau velocity.
        let maximum = (high + excursion).min(cap).min(2.0 / seconds).max(minimum);
        let (velocity, phases) = limits.fit_plateau(seconds, entry, exit, minimum, maximum)?;
        let acceleration = ramp_slope(entry, velocity, phases.first);
        let deceleration = -ramp_slope(velocity, exit, phases.last);
        if !limits.allows(acceleration) || !limits.allows(-deceleration) {
            return Err(INFEASIBLE);
        }
        Ok(Self {
            total_duration: duration,
            boundaries: Some((entry, exit)),
            time_scale: 1.0,
            acceleration_time: phases.first,
            cruise_time: phases.cruise,
            deceleration_time: phases.last,
            acceleration,
            deceleration,
            cruise_velocity: velocity,
            acceleration_distance: entry.midpoint(velocity) * phases.first,
            braking_start_progress: velocity
                .mul_add(phases.cruise, entry.midpoint(velocity) * phases.first),
            cruise_distance: velocity * phases.cruise,
        })
    }

    /**
     * Evaluate the fitted phases using their signed slopes and integrated
     * progress. Exact endpoints use the adjacent phase's acceleration.
     */
    pub(super) fn sample_with_boundaries(
        &self,
        elapsed: Duration,
        entry: Scalar,
        exit: Scalar,
    ) -> ProfileSample {
        let first = self.acceleration_time;
        let last = self.deceleration_time;
        let last_slope = -self.deceleration;
        if elapsed.is_zero() {
            let slope = if first > 0.0 {
                self.acceleration
            } else if self.cruise_time > 0.0 {
                0.0
            } else {
                last_slope
            };
            return ProfileSample::new(0.0, Some(entry), Some(slope), None);
        }
        if elapsed == self.total_duration {
            let slope = if last > 0.0 {
                last_slope
            } else if self.cruise_time > 0.0 {
                0.0
            } else {
                self.acceleration
            };
            return ProfileSample::new(1.0, Some(exit), Some(slope), None);
        }

        let time = elapsed.as_secs_f64();
        let remaining = (self.total_duration - elapsed).as_secs_f64();
        let plateau = self.cruise_velocity;
        let only_first_ramp = self.cruise_time == 0.0 && last == 0.0;
        let (progress, velocity, acceleration, jerk) = if time < first || only_first_ramp {
            let ramp_remaining = if only_first_ramp {
                remaining
            } else {
                first - time
            };
            let velocity = ramp_velocity(entry, plateau, time, ramp_remaining, first);
            (
                entry.midpoint(velocity) * time,
                velocity,
                self.acceleration,
                Some(0.0),
            )
        } else if last > 0.0 && (self.cruise_time == 0.0 || remaining <= last) {
            let local = (last - remaining).max(0.0);
            let velocity = ramp_velocity(plateau, exit, local, remaining.min(last), last);
            let last_start = self.braking_start_progress;
            let previous_slope = if self.cruise_time > 0.0 {
                0.0
            } else {
                self.acceleration
            };
            let at_join = remaining == last || (self.cruise_time == 0.0 && time == first);
            (
                plateau.midpoint(velocity).mul_add(local, last_start),
                velocity,
                last_slope,
                (!at_join || previous_slope == last_slope).then_some(0.0),
            )
        } else {
            (
                plateau.mul_add(
                    (time - first).min(self.cruise_time),
                    self.acceleration_distance,
                ),
                plateau,
                0.0,
                (time != first || self.acceleration == 0.0).then_some(0.0),
            )
        };
        ProfileSample::new(
            progress.clamp(0.0, 1.0),
            Some(velocity),
            Some(acceleration),
            jerk,
        )
    }
}

struct RampLimits {
    acceleration: Scalar,
    deceleration: Scalar,
}

impl RampLimits {
    /**
     * Return the duration of a ramp at the applicable signed slope limit.
     */
    fn ramp_time(&self, start: Scalar, end: Scalar) -> Scalar {
        if end == start {
            return 0.0;
        }
        let limit = if end > start {
            self.acceleration
        } else {
            self.deceleration
        };
        let raw = (end - start).abs() / limit;
        // A nonzero ramp must never collapse to a zero-time velocity jump.
        if raw.is_subnormal() || raw == 0.0 {
            raw.next_up()
        } else {
            raw
        }
    }

    /**
     * Check the effective signed slope, allowing roundoff at the limit.
     */
    fn allows(&self, slope: Scalar) -> bool {
        slope.is_finite()
            && slope <= self.acceleration * (1.0 + ROUNDING)
            && -slope <= self.deceleration * (1.0 + ROUNDING)
    }

    /**
     * Find the plateau speed whose integrated ramp and cruise distance is one.
     * Integrated distance is monotone in plateau speed since increasing it
     * raises the velocity pointwise.
     */
    fn fit_plateau(
        &self,
        seconds: Scalar,
        entry: Scalar,
        exit: Scalar,
        mut lower: Scalar,
        mut upper: Scalar,
    ) -> Result<(Scalar, PhaseTimes), ProfileError> {
        let phases_at = |velocity| {
            let first = self.ramp_time(entry, velocity);
            let last = self.ramp_time(velocity, exit);
            let ramp_time = first + last;
            let scale = if ramp_time > seconds {
                seconds / ramp_time
            } else {
                1.0
            };
            PhaseTimes {
                first: first * scale,
                cruise: (seconds - ramp_time).max(0.0),
                last: last * scale,
            }
        };
        let distance_at = |velocity, phases: PhaseTimes| {
            let first_distance = entry.midpoint(velocity) * phases.first;
            let last_start = velocity.mul_add(phases.cruise, first_distance);
            velocity.midpoint(exit).mul_add(phases.last, last_start)
        };
        // An excursion rounded outward by a single bit can consume more
        // than the entire duration. Move inside the ramp-time envelope
        // before selecting an otherwise exact area at that endpoint.
        let exceeds_time =
            |speed| self.ramp_time(entry, speed) + self.ramp_time(speed, exit) > seconds;
        if upper > entry.max(exit) && exceeds_time(upper) {
            upper = upper.next_down();
        }
        if lower < entry.min(exit) && exceeds_time(lower) {
            lower = lower.next_up();
        }
        let lower_phases = phases_at(lower);
        let upper_phases = phases_at(upper);
        let lower_distance = distance_at(lower, lower_phases);
        let upper_distance = distance_at(upper, upper_phases);
        if lower_distance > 1.0 + ROUNDING || upper_distance < 1.0 - ROUNDING {
            return Err(INFEASIBLE);
        }
        let mut best = if (lower_distance - 1.0).abs() < (upper_distance - 1.0).abs() {
            (lower, lower_phases, (lower_distance - 1.0).abs())
        } else {
            (upper, upper_phases, (upper_distance - 1.0).abs())
        };
        for _ in 0..64 {
            // Nonnegative float bit patterns are ordered by value. Bisecting
            // these patterns also resolves roots near zero in at most 64 steps.
            let velocity = Scalar::from_bits(lower.to_bits().midpoint(upper.to_bits()));
            if best.2 == 0.0 || velocity == lower || velocity == upper {
                break;
            }
            let phases = phases_at(velocity);
            let distance = distance_at(velocity, phases);
            let residual = (distance - 1.0).abs();
            if residual < best.2 {
                best = (velocity, phases, residual);
            }
            if distance < 1.0 {
                lower = velocity;
            } else {
                upper = velocity;
            }
        }
        if best.2 > ROUNDING || !best.2.is_finite() {
            return Err(INFEASIBLE);
        }
        Ok((best.0, best.1))
    }
}

#[derive(Clone, Copy)]
struct PhaseTimes {
    first: Scalar,
    cruise: Scalar,
    last: Scalar,
}

/**
 * Return the signed ramp slope. An absent, unchanged ramp has zero slope.
 */
fn ramp_slope(start: Scalar, end: Scalar, time: Scalar) -> Scalar {
    if start == end {
        0.0
    } else {
        (end - start) / time
    }
}

/**
 * Interpolate from the nearer endpoint to preserve velocity near zero.
 */
fn ramp_velocity(
    start: Scalar,
    end: Scalar,
    time: Scalar,
    remaining: Scalar,
    total: Scalar,
) -> Scalar {
    if time <= remaining {
        (end - start).mul_add(time / total, start)
    } else {
        (start - end).mul_add(remaining / total, end)
    }
}
