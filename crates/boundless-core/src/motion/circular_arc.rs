//! Programmed circular geometry in an ordered Cartesian plane.

use super::circular_path::is_linear_millimeter_space;
use crate::{
    AxisSpace, AxisUnit, MotionError, Path, PathLength, PlanningError, Position,
    validate_path_sample,
};
use boundless_math::Scalar;
use std::f64::consts::{FRAC_PI_2, TAU};

/**
 * A finite arc of at most one revolution. The two ordered axis indices
 * define the positive rotation from the first axis towards the second.
 * All other coordinates stay at their supplied center values.
 */
#[derive(Clone, Debug)]
pub struct CircularArc {
    center: Position,
    pub(super) plane: [usize; 2],
    radius: Scalar,
    initial: [Scalar; 2],
    initial_low: [Scalar; 2],
    sweep: Scalar,
    length: PathLength,
}

/**
 * Geometry evaluated once for both the position and the time derivatives.
 */
pub(super) struct Frame {
    pub position: [Scalar; 2],
    pub radial: [Scalar; 2],
    pub tangent: [Scalar; 2],
}

impl CircularArc {
    /**
     * Construct an arc in a homogeneous linear millimeter space. Angles
     * are radians. A negative sweep selects clockwise travel. Reject a
     * zero sweep, an unrepresentable circle or indistinguishable endpoints
     * on a partial arc. A full turn deliberately shares its endpoints.
     */
    pub fn new(
        center: Position,
        plane: [usize; 2],
        radius: Scalar,
        start_angle: Scalar,
        sweep: Scalar,
    ) -> Result<Self, PlanningError> {
        let invalid = PlanningError::UnsupportedGeometry;
        let length = radius * sweep.abs();
        if !is_linear_millimeter_space(&center)
            || plane[0] == plane[1]
            || !radius.is_finite()
            || radius <= 0.
            || !start_angle.is_finite()
            || !sweep.is_finite()
            || sweep.abs() > TAU
            || !length.is_finite()
            || length <= 0.
        {
            return Err(invalid);
        }
        for axis in plane {
            let Some(&origin) = center.as_slice().get(axis) else {
                return Err(invalid);
            };
            if !(origin.abs() + radius).is_finite()
                || (origin + radius == origin && origin - radius == origin)
            {
                return Err(invalid);
            }
        }
        let (initial, initial_low) = if start_angle.abs() <= TAU {
            let (initial, base, offset, _) = rotate([1., 0.], [0.; 2], start_angle, 1.);
            let low = std::array::from_fn(|i| (base[i] - initial[i]) + offset[i]);
            (initial, low)
        } else {
            let (sin, cos) = start_angle.sin_cos();
            let initial = [cos, sin];
            let mut low = [0.; 2];
            for i in 0..2 {
                if initial[i].abs() == 1. {
                    low[i] = -initial[i] * initial[1 - i] * initial[1 - i] / 2.;
                }
            }
            (initial, low)
        };
        let arc = Self {
            center,
            plane,
            radius,
            initial,
            initial_low,
            sweep,
            length: PathLength::new(length, AxisUnit::Millimeters)?,
        };
        let start = arc.frame(0.).position;
        let end = arc.frame(1.).position;
        if start.into_iter().chain(end).any(|q| !q.is_finite())
            || (sweep.abs() != TAU && start == end)
        {
            return Err(invalid);
        }
        Ok(arc)
    }

    /**
     * Return the finite, unsigned distance in millimeters.
     */
    pub fn length(&self) -> &PathLength {
        &self.length
    }

    /**
     * Return the strictly positive radius in millimeters.
     */
    pub fn radius(&self) -> Scalar {
        self.radius
    }

    /**
     * Keep the initial angle separate so a short sweep cannot disappear
     * when added to a large starting angle. Evaluate a small residual as
     * a local displacement to preserve sag near a translated extremum.
     */
    pub(super) fn frame(&self, progress: Scalar) -> Frame {
        let (radial, base, offset, low) =
            rotate(self.initial, self.initial_low, self.sweep, progress);
        let position = std::array::from_fn(|i| {
            let center = self.center.as_slice()[self.plane[i]];
            let origin = self.radius.mul_add(base[i], center);
            let position = if origin.abs() < self.radius {
                self.radius.mul_add(offset[i], origin)
            } else {
                self.radius.mul_add(radial[i], center)
            };
            self.radius.mul_add(low[i], position)
        });
        let sign = self.sweep.signum();
        Frame {
            position,
            radial,
            tangent: [-sign * radial[1], sign * radial[0]],
        }
    }
}

/**
 * Reduce a bounded rotation to the nearest quarter turn, preserving the
 * four cardinal directions and the exact identity at either full turn.
 * Return the rotated radius, its quadrant origin and local displacement.
 */
pub(super) fn rotate(
    initial: [Scalar; 2],
    low: [Scalar; 2],
    sweep: Scalar,
    progress: Scalar,
) -> ([Scalar; 2], [Scalar; 2], [Scalar; 2], [Scalar; 2]) {
    let quarter = (sweep * progress / FRAC_PI_2).round();
    let quadrant = |[x, y]: [Scalar; 2]| match (quarter as i32).rem_euclid(4) {
        0 => [x, y],
        1 => [-y, x],
        2 => [-x, -y],
        _ => [y, -x],
    };
    let base = quadrant(initial);
    // Preserve the residual even one representable progress before a turn.
    let residual = sweep.mul_add(progress, -quarter * FRAC_PI_2);
    let (sin, cos) = residual.sin_cos();
    // cos(t) - 1 = -sin(t)^2 / (1 + cos(t)), with |t| <= pi/4.
    let sag = -sin * (sin / (1. + cos));
    let displacement = |[u, v]: [Scalar; 2]| [u.mul_add(sag, -v * sin), v.mul_add(sag, u * sin)];
    let offset = displacement(base);
    let [u, v] = base;
    let low = quadrant(low);
    let low_offset = displacement(low);
    (
        [u + offset[0], v + offset[1]],
        base,
        offset,
        [low[0] + low_offset[0], low[1] + low_offset[1]],
    )
}

impl Path for CircularArc {
    /**
     * Borrow the center's ordered axes.
     */
    fn axis_space(&self) -> &AxisSpace {
        self.center.axis_space()
    }

    /**
     * Sample normalized arc distance into caller-owned storage.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(self.axis_space(), progress, output)?;
        output.copy_from_slice(self.center.as_slice());
        for (index, value) in self.plane.into_iter().zip(self.frame(progress).position) {
            if !value.is_finite() {
                return Err(MotionError::NonFiniteCoordinate { index });
            }
            output[index] = value;
        }
        Ok(())
    }
}
