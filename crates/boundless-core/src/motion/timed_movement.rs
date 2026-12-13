use std::time::Duration;

use boundless_math::Scalar;

use super::{
    commanded_velocity::affine_velocity,
    movement_buffer::MovementBuffer,
    path::sample_checked,
    profile::{
        MotionProfile, ProfileError, ProfileSample, UniformProfile, validate_profile_sample,
    },
};
use crate::{
    AxisSpace, CommandedVelocity, LinearPath, MotionError, MotionTiming, Path, PathLength,
    PathVelocity, Position, TimedMovementSample, validate_path_sample,
};

/// A geometric path composed with an owned temporal motion profile.
pub struct TimedMovement {
    path: Box<dyn Path>,
    profile: Box<dyn MotionProfile>,
    timing: MotionTiming,
    path_length: Option<PathLength>,
    path_velocity_unit: Option<PathVelocity>,
    commanded_velocity: Option<CommandedVelocity>,
    start: Position,
    target: Position,
}

impl TimedMovement {
    /**
     * Validate the duration and both geometric endpoints before storing an
     * owned path. This constructor retains legacy uniform progression.
     */
    pub fn new(path: impl Path + 'static, duration: Duration) -> Result<Self, MotionError> {
        Self::from_boxed(Box::new(path), duration)
    }

    /**
     * Compose an owned path with an application-supplied temporal profile.
     */
    pub fn with_profile(
        path: impl Path + 'static,
        profile: impl MotionProfile + 'static,
    ) -> Result<Self, MotionError> {
        Self::from_boxed_with_profile(Box::new(path), Box::new(profile))
    }

    /**
     * Validate the duration and both geometric endpoints of a dynamically
     * selected owned path using legacy uniform progression.
     */
    pub fn from_boxed(path: Box<dyn Path>, duration: Duration) -> Result<Self, MotionError> {
        if duration.is_zero() {
            return Err(MotionError::ZeroDuration);
        }
        Self::assemble(
            path,
            Box::new(UniformProfile::new(duration)?),
            duration.into(),
            None,
        )
    }

    /**
     * Compose a dynamically selected path with a dynamically selected profile.
     */
    pub fn from_boxed_with_profile(
        path: Box<dyn Path>,
        profile: Box<dyn MotionProfile>,
    ) -> Result<Self, MotionError> {
        let timing = MotionTiming::Duration(profile.duration());
        Self::assemble(path, profile, timing, None)
    }

    /**
     * Retain the timing request and measurement alongside legacy uniform
     * execution.
     */
    pub(super) fn from_plan(
        path: LinearPath,
        duration: Duration,
        timing: MotionTiming,
        path_length: Option<PathLength>,
    ) -> Result<Self, MotionError> {
        if duration.is_zero() {
            return Err(MotionError::ZeroDuration);
        }
        Self::from_plan_with_profile(
            path,
            Box::new(UniformProfile::new(duration)?),
            timing,
            path_length,
        )
    }

    /**
     * Retain planner metadata while composing a generated temporal profile.
     */
    pub(super) fn from_plan_with_profile(
        path: impl Into<crate::Geometry>,
        profile: Box<dyn MotionProfile>,
        timing: MotionTiming,
        path_length: Option<PathLength>,
    ) -> Result<Self, MotionError> {
        Self::assemble(path.into().into_path(), profile, timing, path_length)
    }

    /**
     * Validate profile endpoints, geometric endpoints, and affine length before
     * storing the composed movement. The profile is the duration authority.
     */
    fn assemble(
        path: Box<dyn Path>,
        profile: Box<dyn MotionProfile>,
        timing: MotionTiming,
        path_length: Option<PathLength>,
    ) -> Result<Self, MotionError> {
        let duration = profile.duration();
        if duration.is_zero() {
            return Err(MotionError::Profile(ProfileError::ZeroDuration));
        }
        let initial = profile.sample(Duration::ZERO)?;
        validate_profile_sample(&initial)?;
        if initial.progress() != 0.0 {
            return Err(ProfileError::InvalidInitialProgress(initial.progress()).into());
        }
        let final_sample = profile.sample(duration)?;
        validate_profile_sample(&final_sample)?;
        if final_sample.progress() != 1.0 {
            return Err(ProfileError::InvalidFinalProgress(final_sample.progress()).into());
        }

        let axis_space = path.axis_space();
        let mut output = vec![0.0; axis_space.dimension()];
        sample_checked(path.as_ref(), 0.0, &mut output)?;
        let start = axis_space.position(output.as_slice())?;
        sample_checked(path.as_ref(), 1.0, &mut output)?;
        let target = axis_space.position(output)?;
        let local = checked_displacement(path.as_ref())?;
        let path_length = path_length
            .or_else(|| path.arc_length_path().map(|curve| curve.length()))
            .or_else(|| {
                path.has_linear_progress()
                    .then(|| super::metric::measure_affine(&start, &target, local).ok())
                    .flatten()
            });
        let path_velocity_unit = path_length
            .as_ref()
            .map(|length| PathVelocity::unit_template(length.unit()));
        let commanded_velocity = (path.has_linear_progress() && profile.has_uniform_progress())
            .then(|| {
                CommandedVelocity::linear(&start, &target, local, duration, path_length.as_ref())
            });
        Ok(Self {
            path,
            profile,
            timing,
            path_length,
            path_velocity_unit,
            commanded_velocity,
            start,
            target,
        })
    }

    /**
     * Return the immutable definitions validated at construction.
     */
    pub fn axis_space(&self) -> &AxisSpace {
        self.start.axis_space()
    }

    /**
     * Return the authoritative movement duration supplied by the profile.
     */
    pub fn duration(&self) -> Duration {
        self.profile.duration()
    }

    /**
     * Return the original programming request used to construct the movement.
     */
    pub fn timing(&self) -> MotionTiming {
        self.timing
    }

    /**
     * Borrow the measured path length, if available.
     */
    pub fn path_length(&self) -> Option<&PathLength> {
        self.path_length.as_ref()
    }

    /**
     * Borrow the temporal profile in use.
     */
    pub fn profile(&self) -> &dyn MotionProfile {
        self.profile.as_ref()
    }

    /**
     * Report whether the active profile guarantees uniform progression.
     */
    pub fn has_uniform_progress(&self) -> bool {
        self.profile.has_uniform_progress()
    }

    /**
     * Borrow the constant analytical interior velocity, available only when
     * both the geometry and the profile declare uniform progression.
     */
    pub fn commanded_velocity(&self) -> Option<&CommandedVelocity> {
        self.commanded_velocity.as_ref()
    }

    /**
     * Borrow the validated absolute position at elapsed time zero.
     */
    pub fn start(&self) -> &Position {
        &self.start
    }

    /**
     * Borrow the validated absolute position at the full duration.
     */
    pub fn target(&self) -> &Position {
        &self.target
    }

    /**
     * Sample the temporal profile and validate its normalized result.
     */
    pub fn profile_sample_at(&self, elapsed: Duration) -> Result<ProfileSample, MotionError> {
        let duration = self.duration();
        if elapsed > duration {
            return Err(MotionError::ElapsedOutOfRange { elapsed, duration });
        }
        let sample = self.profile.sample(elapsed)?;
        validate_profile_sample(&sample)?;
        if elapsed.is_zero() && sample.progress() != 0.0 {
            return Err(ProfileError::InvalidInitialProgress(sample.progress()).into());
        }
        if elapsed == duration && sample.progress() != 1.0 {
            return Err(ProfileError::InvalidFinalProgress(sample.progress()).into());
        }
        Ok(sample)
    }

    /**
     * Return normalized progress for elapsed time in [zero, duration].
     */
    pub fn progress_at(&self, elapsed: Duration) -> Result<Scalar, MotionError> {
        Ok(self.profile_sample_at(elapsed)?.progress())
    }

    /**
     * Derive instantaneous physical axis velocities for affine or certified
     * arc-length geometry. Sampling-only nonlinear paths and profiles without
     * a normalized velocity derivative leave the diagnostic unavailable.
     */
    pub fn commanded_velocity_at(
        &self,
        elapsed: Duration,
    ) -> Result<Option<CommandedVelocity>, MotionError> {
        let sample = self.profile_sample_at(elapsed)?;
        self.velocity_from_profile_sample(&sample)
    }

    /**
     * Return physical axis accelerations using the geometric and temporal
     * chain rule. If a required profile derivative is unavailable, return None.
     */
    pub fn axis_acceleration_at(
        &self,
        elapsed: Duration,
    ) -> Result<Option<Vec<Scalar>>, MotionError> {
        let sample = self.profile_sample_at(elapsed)?;
        let Some(progress_velocity) = sample.velocity() else {
            return Ok(None);
        };
        let Some(progress_acceleration) = sample.acceleration() else {
            return Ok(None);
        };
        let local = checked_displacement(self.path.as_ref())?;
        let mut axes = Vec::with_capacity(self.axis_space().dimension());
        for axis in 0..self.axis_space().dimension() {
            let (first, second) = if let Some(curve) = self.path.arc_length_path() {
                let derivatives = curve.derivatives(sample.progress(), axis)?;
                (derivatives.first, derivatives.second)
            } else if self.path.has_linear_progress() {
                let acceleration = match local {
                    Some(delta) => affine_velocity(0.0, delta[axis], progress_acceleration),
                    None => affine_velocity(
                        self.start.as_slice()[axis],
                        self.target.as_slice()[axis],
                        progress_acceleration,
                    ),
                };
                let Some(acceleration) = acceleration else {
                    return Ok(None);
                };
                axes.push(acceleration);
                continue;
            } else {
                return Ok(None);
            };
            let acceleration =
                second * progress_velocity * progress_velocity + first * progress_acceleration;
            if !acceleration.is_finite() {
                return Ok(None);
            }
            axes.push(acceleration);
        }
        Ok(Some(axes))
    }

    /**
     * Return signed axis jerk in coordinate units per second cubed on an
     * affine path. Preserve the profile's one-sided convention. A missing
     * derivative, unrepresentable product or nonlinear path is unavailable.
     */
    pub fn axis_jerk_at(&self, elapsed: Duration) -> Result<Option<Vec<Scalar>>, MotionError> {
        let sample = self.profile_sample_at(elapsed)?;
        let Some(jerk) = sample.jerk() else {
            return Ok(None);
        };
        if !self.path.has_linear_progress() {
            return Ok(None);
        }
        let local = checked_displacement(self.path.as_ref())?;
        Ok((0..self.axis_space().dimension())
            .map(|axis| match local {
                Some(displacement) => affine_velocity(0.0, displacement[axis], jerk),
                None => affine_velocity(
                    self.start.as_slice()[axis],
                    self.target.as_slice()[axis],
                    jerk,
                ),
            })
            .collect())
    }

    /**
     * Sample one coherent position, profile, and velocity observation.
     *
     * The temporal profile is evaluated exactly once and every returned value
     * originates from that evaluation.
     */
    pub fn sample_at(&self, elapsed: Duration) -> Result<TimedMovementSample, MotionError> {
        let profile_sample = self.profile_sample_at(elapsed)?;
        let position = self.position_from_profile_sample(&profile_sample)?;
        let commanded_velocity = self.velocity_from_profile_sample(&profile_sample)?;
        Ok(TimedMovementSample::new(
            position,
            profile_sample,
            commanded_velocity,
        ))
    }

    /**
     * Sample one coherent observation into storage allocated by `MovementBuffer::new`.
     * On failure the previous position remains and velocity becomes unavailable.
     * Keep movements alive through reuse or call MovementBuffer::clear_velocity
     * outside interpolation before releasing the last custom path unit owner.
     */
    pub fn sample_into(
        &self,
        elapsed: Duration,
        buffer: &mut MovementBuffer,
        velocity: bool,
    ) -> Result<ProfileSample, MotionError> {
        buffer.set_velocity_available(false);
        if !buffer.is_compatible(self.axis_space()) {
            return Err(MotionError::IncompatibleAxisSpace);
        }
        let profile_sample = self.profile_sample_at(elapsed)?;
        let progress = profile_sample.progress();
        let endpoint = if progress == 0.0 {
            Some(&self.start)
        } else if progress == 1.0 {
            Some(&self.target)
        } else {
            None
        };
        if endpoint.is_none() {
            sample_checked(self.path.as_ref(), progress, buffer.coordinates_mut())?;
        }
        // Disabling publication must preserve all fallible geometry checks.
        if !velocity && self.path.has_linear_progress() {
            if profile_sample.velocity().is_some() {
                checked_displacement(self.path.as_ref())?;
            }
        } else {
            let available = self.fill_velocity_from_profile_sample(
                &profile_sample,
                buffer.commanded_velocity_mut(),
            )?;
            buffer.set_velocity_available(velocity && available);
        }
        if let Some(endpoint) = endpoint {
            buffer.commit_position(endpoint);
        } else {
            buffer.commit_coordinates()?;
        }
        Ok(profile_sample)
    }

    /**
     * Evaluate geometry from an already validated profile sample.
     */
    fn position_from_profile_sample(
        &self,
        sample: &ProfileSample,
    ) -> Result<Position, MotionError> {
        let progress = sample.progress();
        if progress == 0.0 {
            return Ok(self.start.clone());
        }
        if progress == 1.0 {
            return Ok(self.target.clone());
        }
        let mut output = vec![0.0; self.axis_space().dimension()];
        sample_checked(self.path.as_ref(), progress, &mut output)?;
        Ok(self.axis_space().position(output)?)
    }

    /**
     * Derive physical velocity diagnostics from an already obtained sample.
     */
    fn velocity_from_profile_sample(
        &self,
        sample: &ProfileSample,
    ) -> Result<Option<CommandedVelocity>, MotionError> {
        if sample.velocity().is_none() {
            return Ok(None);
        }
        if let Some(cached) = &self.commanded_velocity {
            checked_displacement(self.path.as_ref())?;
            return Ok(Some(cached.clone()));
        }
        if !self.path.has_linear_progress() && self.path.arc_length_path().is_none() {
            return Ok(None);
        }
        let mut output = CommandedVelocity::reusable(self.axis_space().dimension());
        let available = self.fill_velocity_from_profile_sample(sample, &mut output)?;
        Ok(available.then(|| output.into_shared()))
    }

    /**
     * Apply the same signed derivative calculation to owned and reusable samples.
     */
    fn fill_velocity_from_profile_sample(
        &self,
        sample: &ProfileSample,
        output: &mut CommandedVelocity,
    ) -> Result<bool, MotionError> {
        let Some(velocity) = sample.velocity() else {
            return Ok(false);
        };
        if self.path.has_linear_progress() {
            let local = checked_displacement(self.path.as_ref())?;
            if let Some(cached) = &self.commanded_velocity {
                output.copy_values_from(cached);
                return Ok(true);
            }
            for (axis, component) in output.reusable_axis_velocities_mut().iter_mut().enumerate() {
                *component = match local {
                    Some(displacement) => affine_velocity(0.0, displacement[axis], velocity),
                    None => affine_velocity(
                        self.start.as_slice()[axis],
                        self.target.as_slice()[axis],
                        velocity,
                    ),
                };
            }
        } else if let Some(curve) = self.path.arc_length_path() {
            for (axis, component) in output.reusable_axis_velocities_mut().iter_mut().enumerate() {
                *component =
                    scale_diagnostic(curve.derivatives(sample.progress(), axis)?.first, velocity);
            }
        } else {
            return Ok(false);
        }
        let path_value = self
            .path_length
            .as_ref()
            .and_then(|length| affine_velocity(0.0, length.value(), velocity));
        output.set_path_value(path_value, self.path_velocity_unit.as_ref());
        Ok(true)
    }

    /**
     * Write a position for an explicitly supplied elapsed time in
     * [zero, duration]. The buffer must match the movement axis dimension.
     */
    pub fn sample(&self, elapsed: Duration, output: &mut [Scalar]) -> Result<(), MotionError> {
        let progress = self.progress_at(elapsed)?;
        if elapsed.is_zero() || elapsed == self.duration() {
            validate_path_sample(self.axis_space(), 0.0, output)?;
            let endpoint = if elapsed.is_zero() {
                &self.start
            } else {
                &self.target
            };
            output.copy_from_slice(endpoint.as_slice());
        } else {
            sample_checked(self.path.as_ref(), progress, output)?;
        }
        Ok(())
    }

    /**
     * Return an absolute position associated with this movement's axis space.
     */
    pub fn position_at(&self, elapsed: Duration) -> Result<Position, MotionError> {
        let sample = self.profile_sample_at(elapsed)?;
        self.position_from_profile_sample(&sample)
    }
}

/**
 * Check every borrowed extension slice before indexing, even if a custom
 * implementation changes its answer after planning.
 */
fn checked_displacement(path: &dyn Path) -> Result<Option<&[Scalar]>, MotionError> {
    let Some(values) = path.local_displacement() else {
        return Ok(None);
    };
    let expected = path.axis_space().dimension();
    if values.len() != expected {
        return Err(MotionError::OutputDimension {
            expected,
            actual: values.len(),
        });
    }
    if let Some(index) = values.iter().position(|v| !v.is_finite()) {
        return Err(MotionError::NonFiniteCoordinate { index });
    }
    Ok(Some(values))
}

/**
 * Scale a curve derivative without exposing non-finite or nonzero underflowed
 * velocity values as physical diagnostics.
 */
fn scale_diagnostic(derivative: Scalar, scale: Scalar) -> Option<Scalar> {
    if derivative == 0.0 || scale == 0.0 {
        return Some(0.0);
    }
    let value = derivative * scale;
    (value.is_finite() && value != 0.0).then_some(value)
}
