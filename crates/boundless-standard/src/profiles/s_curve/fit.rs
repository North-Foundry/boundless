use std::time::Duration;

use super::{Limits, SCurveProfile, Transition, conservative_duration};
use boundless_sdk::{ProfileError, Scalar};

#[cfg(test)]
mod tests;

const GRID_INFEASIBLE: ProfileError = ProfileError::InfeasibleProfile {
    reason: "boundary speeds cannot cover unit distance at a representable nanosecond duration",
};

/**
 * Fit unit distance on the duration grid, with both boundary speeds pinned.
 */
pub(super) fn generate(
    limits: Limits,
    entry: Scalar,
    exit: Scalar,
) -> Result<SCurveProfile, ProfileError> {
    let fit = Fit {
        limits,
        entry,
        exit,
    };
    let low = entry.min(exit);
    let high = entry.max(exit);
    let direct = fit.plateau(high);
    let distance = fit.ramp_distance(direct);
    // A pure change can lie on the grid while the division, square root
    // and area product round just above it. Recompute the signed ramps
    // for that grid point and subject them to the usual limit checks.
    if (distance - 1.0).abs() <= 8.0 * Scalar::EPSILON
        && let Ok(duration) = Duration::try_from_secs_f64(direct.time())
        && duration.as_nanos() <= u128::from(u64::MAX)
        && !duration.is_zero()
    {
        let scale = duration.as_secs_f64() / direct.time();
        if (scale - 1.0).abs() <= 8.0 * Scalar::EPSILON
            && let Ok(profile) = fit.build(
                duration,
                Plateau {
                    speed: high,
                    first: dilate(direct.first, scale),
                    last: dilate(direct.last, scale),
                },
            )
        {
            return Ok(profile);
        }
    }
    if distance > 1.0 {
        return fit.fit_deep_dip(low);
    }

    // Both ramp distances increase with peak speed above the endpoints.
    // Raising a feasible peak replaces cruise with time at higher speeds.
    let peak = fit.plateau(last_true(high, limits.velocity, |speed| {
        fit.ramp_distance(fit.plateau(speed)) <= 1.0
    }));
    let seconds = fit.travel_time(peak);
    let (duration, scale) = conservative_duration(seconds)?;
    if high == 0.0 {
        return fit.build(
            duration,
            Plateau {
                speed: peak.speed / scale,
                first: dilate(peak.first, scale),
                last: dilate(peak.last, scale),
            },
        );
    }

    if let Ok(profile) = fit.fit_peak(duration, peak) {
        return Ok(profile);
    }
    if let Ok(profile) = fit.fit_direct(duration) {
        return Ok(profile);
    }
    let floor = fit.dip_floor(duration.as_secs_f64())?;
    fit.fit_area(duration, floor, low).or_else(|error| {
        // A later dip only helps when newly reachable plateau speeds cross
        // unit ramp area on the lower side of the concave dip-distance curve.
        if floor > 0.0 && fit.ramp_distance(fit.plateau(floor)) > 1.0 {
            fit.fit_deep_dip(floor)
        } else {
            Err(error)
        }
    })
}

#[derive(Clone, Copy)]
struct Fit {
    limits: Limits,
    entry: Scalar,
    exit: Scalar,
}

#[derive(Clone, Copy)]
struct Plateau {
    speed: Scalar,
    first: Transition,
    last: Transition,
}

impl Fit {
    /**
     * Construct the fastest signed transitions through a plateau speed.
     */
    fn plateau(self, speed: Scalar) -> Plateau {
        Plateau {
            speed,
            first: self.limits.transition(self.entry, speed),
            last: self.limits.transition(speed, self.exit),
        }
    }

    /**
     * Integrate the two transitions without a cruise.
     */
    fn ramp_distance(self, plateau: Plateau) -> Scalar {
        plateau.first.distance(self.entry, plateau.speed)
            + plateau.last.distance(plateau.speed, self.exit)
    }

    /**
     * Fill the distance left by the transitions at the plateau speed.
     */
    fn travel_time(self, plateau: Plateau) -> Scalar {
        let remaining = 1.0 - self.ramp_distance(plateau);
        if remaining == 0.0 {
            plateau.time()
        } else {
            plateau.time() + remaining / plateau.speed
        }
    }

    /**
     * Integrate the transitions and the residual cruise at a fixed duration.
     */
    fn timed_distance(self, seconds: Scalar, plateau: Plateau) -> Scalar {
        let cruise = seconds - plateau.time();
        plateau.speed.mul_add(cruise, self.ramp_distance(plateau))
    }

    /**
     * Lower the peak with its original transition times. The area is affine
     * in peak speed and both transition magnitudes decrease on this interval.
     */
    fn fit_peak(self, duration: Duration, peak: Plateau) -> Result<SCurveProfile, ProfileError> {
        let seconds = duration.as_secs_f64();
        let high = self.entry.max(self.exit);
        let excess = self.timed_distance(seconds, peak) - 1.0;
        let speed = peak.speed - excess / (seconds - 0.5 * peak.time());
        if (high..=peak.speed).contains(&speed) {
            let mut plateau = Plateau { speed, ..peak };
            if speed == self.entry {
                plateau.first = self.limits.transition(self.entry, speed);
            }
            if speed == self.exit {
                plateau.last = self.limits.transition(speed, self.exit);
            }
            if let Ok(profile) = self.build(duration, plateau) {
                return Ok(profile);
            }
        }
        self.fit_area(duration, high, peak.speed)
    }

    /**
     * Shift one direct transition between two endpoint coasts. Moving one
     * second of coast from exit to entry changes area by entry minus exit.
     */
    fn fit_direct(self, duration: Duration) -> Result<SCurveProfile, ProfileError> {
        if self.entry == self.exit {
            return self.build(duration, self.plateau(self.entry));
        }
        let direct = self.limits.transition(self.entry, self.exit);
        let spare = duration.as_secs_f64() - direct.time();
        if !spare.is_finite() || spare < 0.0 {
            return Err(GRID_INFEASIBLE);
        }
        let initial_coast = self
            .exit
            .mul_add(-spare, 1.0 - direct.distance(self.entry, self.exit))
            / (self.entry - self.exit);
        SCurveProfile::coasts(
            self.limits,
            duration,
            self.entry,
            self.exit,
            direct,
            initial_coast.clamp(0.0, spare),
        )
    }

    /**
     * Find the longest dip that fits the given time. Both signed transition
     * times decrease as the plateau rises toward the smaller endpoint.
     */
    fn dip_floor(self, seconds: Scalar) -> Result<Scalar, ProfileError> {
        let low = self.entry.min(self.exit);
        if self.plateau(low).time() > seconds {
            return Err(GRID_INFEASIBLE);
        }
        if self.plateau(0.0).time() <= seconds {
            return Ok(0.0);
        }
        Ok(speed_bracket(0.0, low, |speed| self.plateau(speed).time() > seconds).1)
    }

    /**
     * Dip distance is concave: each term is (endpoint + speed) times half
     * a concave, decreasing transition time. Given excess area at the upper
     * speed, the lower feasible branch ends at its unique unit-area crossing.
     */
    fn fit_deep_dip(self, upper: Scalar) -> Result<SCurveProfile, ProfileError> {
        let zero = self.plateau(0.0);
        let area = self.ramp_distance(zero);
        // Near a zero-speed root, dividing an area residual by the
        // plateau speed can turn one ulp into seconds of spurious cruise.
        if (area - 1.0).abs() <= 8.0 * Scalar::EPSILON {
            let (duration, _) = conservative_duration(zero.time())?;
            return self.build(duration, zero);
        }
        if area > 1.0 {
            return Err(GRID_INFEASIBLE);
        }
        let speed = last_true(0.0, upper, |speed| {
            self.ramp_distance(self.plateau(speed)) <= 1.0
        });
        // This root is a no-cruise crossing. Round its transition time,
        // then solve the represented area instead of dividing by speed.
        let seconds = self.plateau(speed).time();
        let fit_dip = |duration: Duration| {
            let floor = self.dip_floor(duration.as_secs_f64())?;
            self.fit_area(duration, floor, self.entry.min(self.exit))
        };
        let first = conservative_duration(seconds).and_then(|(duration, _)| fit_dip(duration));
        first.or_else(|error| {
            // The zero plateau gives a second bracket if rounding at the
            // crossing collapsed the first. Its ramp area is already feasible.
            let (duration, _) = conservative_duration(zero.time())?;
            if duration.as_secs_f64() > seconds || !seconds.is_finite() {
                fit_dip(duration)
            } else {
                Err(error)
            }
        })
    }

    /**
     * Solve the fixed-time area on a connected feasible speed interval.
     * For either signed transition, delta * time'(delta) <= time(delta),
     * so the area derivative is at least the nonnegative cruise duration.
     * Ask the builder to validate both adjacent binary64 root candidates.
     */
    fn fit_area(
        self,
        duration: Duration,
        lower: Scalar,
        upper: Scalar,
    ) -> Result<SCurveProfile, ProfileError> {
        let seconds = duration.as_secs_f64();
        let area = |speed| self.timed_distance(seconds, self.plateau(speed));
        let (lower, upper) = speed_bracket(lower, upper, |speed| area(speed) < 1.0);
        let (first, second) = if (area(lower) - 1.0).abs() <= (area(upper) - 1.0).abs() {
            (lower, upper)
        } else {
            (upper, lower)
        };
        self.build(duration, self.plateau(first)).or_else(|error| {
            if first == second {
                Err(error)
            } else {
                self.build(duration, self.plateau(second))
            }
        })
    }

    /**
     * Delegate phase integration, endpoint and derivative validation.
     */
    fn build(self, duration: Duration, plateau: Plateau) -> Result<SCurveProfile, ProfileError> {
        SCurveProfile::build(
            self.limits,
            duration,
            self.entry,
            plateau.speed,
            self.exit,
            plateau.first,
            plateau.last,
        )
    }
}

impl Plateau {
    /**
     * Return the time occupied by the two transitions.
     */
    fn time(self) -> Scalar {
        self.first.time() + self.last.time()
    }
}

/**
 * Scale both durations of a symmetric transition by the same factor.
 */
fn dilate(transition: Transition, scale: Scalar) -> Transition {
    Transition {
        ramp: transition.ramp * scale,
        hold: transition.hold * scale,
    }
}

/**
 * Find the greatest speed satisfying a decreasing predicate with a true lower bound.
 */
fn last_true(lower: Scalar, upper: Scalar, test: impl Fn(Scalar) -> bool) -> Scalar {
    speed_bracket(lower, upper, test).0
}

/**
 * Bisect ordered nonnegative binary64 values with at most 63 midpoints.
 * Collapse to an endpoint if the interval does not contain a sign change.
 */
fn speed_bracket(
    mut lower: Scalar,
    mut upper: Scalar,
    test: impl Fn(Scalar) -> bool,
) -> (Scalar, Scalar) {
    if test(upper) {
        return (upper, upper);
    }
    if !test(lower) {
        return (lower, lower);
    }
    for _ in 0..63 {
        let speed = Scalar::from_bits(lower.to_bits().midpoint(upper.to_bits()));
        if speed == lower {
            break;
        }
        if test(speed) {
            lower = speed;
        } else {
            upper = speed;
        }
    }
    (lower, upper)
}
