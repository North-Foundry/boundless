//! Feed hold and stop rate filter with its braking reserve.

use crate::{Error, Limits};

/**
 * For cascaded box filters of duration R, clock speed has first difference
 * bounded by 1/R and second difference by 2/R². Leave headroom for the
 * chain-rule terms v/R, 3(a/2)/R and 2v/R² in the resampled path.
 */
pub(crate) fn ramp_width(limits: Limits) -> Result<usize, Error> {
    let seconds = (2. * limits.velocity / limits.acceleration)
        .max(4. * limits.acceleration / limits.jerk)
        .max((6. * limits.velocity / limits.jerk).sqrt());
    let width = (seconds / limits.cycle.as_secs_f64()).ceil() as usize;
    if width > 16384 || seconds > 5. {
        return Err(Error::Configuration);
    }
    Ok(width.max(2))
}

/**
 * Two running averages smooth a binary feed command even if it reverses
 * during a ramp. Initial full rate is safe because the plan starts at rest.
 */
pub(crate) struct Ramp {
    /**
     * Delay line of input values and first filter sums.
     */
    history: Vec<(usize, usize)>,
    /**
     * Next delay line slot to replace.
     */
    index: usize,
    /**
     * Sum of the first filter window.
     */
    first: usize,
    /**
     * Sum of the second filter window.
     */
    second: usize,
}

impl Ramp {
    /**
     * Allocate the delay line outside cyclic work. The width is the number of
     * logical ticks returned by [`ramp_width`].
     */
    pub fn new(width: usize) -> Self {
        Self {
            history: vec![(1, width); width],
            index: 0,
            first: width,
            second: width * width,
        }
    }

    /**
     * Maximum remaining sample demand on a transition to rest, plus lookahead.
     */
    pub fn reserve(&self) -> usize {
        self.history.len() + 4
    }

    /**
     * Return a bounded time increment in source sample intervals.
     */
    pub fn tick(&mut self, run: bool) -> f64 {
        let value = usize::from(run);
        let width = self.history.len();
        let (old, delayed) = self.history[self.index];
        self.first = self.first + value - old;
        self.second = self.second + self.first - delayed;
        self.history[self.index] = (value, self.first);
        self.index = (self.index + 1) % width;
        self.second as f64 / (width * width) as f64
    }
}
