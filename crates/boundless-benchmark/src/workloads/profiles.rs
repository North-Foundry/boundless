//! Motion profile construction, sampling, and generation workloads.

use std::hint::black_box;
use std::sync::OnceLock;
use std::time::Duration;

use boundless_sdk::{
    MotionProfile, MotionProfileGenerator, ProfileError, ProfileSample, ProgressConstraints, Scalar,
};
use boundless_standard::{
    ConstantVelocityProfile, TrapezoidalProfileGenerator, TrapezoidalVelocityProfile,
};

use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

/// Constant-velocity profile construction and sampling.
pub struct ConstantProfileWorkload;
/// Trapezoidal, triangular, and asymmetric profile behavior.
pub struct TrapezoidalProfileWorkload;
/// Profile generator behavior, including explicit unsupported constraints.
pub struct GeneratorWorkload;

impl BenchmarkWorkload for ConstantProfileWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "profiles.constant",
                1,
                "Constant-velocity profile",
                "Measures construction or sampling of uniform normalized progression.",
                BenchmarkCategory::Profiles,
                vec![ParameterSpec::required("operation", ParameterKind::Text)],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let operation = match crate::workloads::common::text(parameters, "operation", "") {
            "construct" => ProfileOperation::Construct,
            "sample" => ProfileOperation::Sample,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported constant profile operation {other:?}"
                )));
            }
        };
        let duration = Duration::from_nanos(
            settings
                .logical_tick_ns
                .saturating_mul(settings.planned_operations().max(2)),
        );
        let profile = ConstantVelocityProfile::new(duration).map_err(profile_error)?;
        Ok(Box::new(PreparedConstantProfile {
            operation,
            duration,
            profile,
            elapsed: duration / 2,
        }))
    }
}

#[derive(Clone, Copy)]
enum ProfileOperation {
    Construct,
    Sample,
}

struct PreparedConstantProfile {
    operation: ProfileOperation,
    duration: Duration,
    profile: ConstantVelocityProfile,
    elapsed: Duration,
}

impl PreparedWorkload for PreparedConstantProfile {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            ProfileOperation::Construct => {
                black_box(ConstantVelocityProfile::new(self.duration).map_err(profile_error)?);
            }
            ProfileOperation::Sample => {
                black_box(self.profile.sample(self.elapsed).map_err(profile_error)?);
            }
        }
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let sample = self.profile.sample(self.elapsed).map_err(profile_error)?;
        if !(0.0..=1.0).contains(&sample.progress()) || !sample.progress().is_finite() {
            return Err(BenchmarkError::new("constant profile progress is invalid"));
        }
        Ok(())
    }
}

impl BenchmarkWorkload for TrapezoidalProfileWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "profiles.trapezoidal",
                1,
                "Trapezoidal profile",
                "Measures trapezoidal, triangular, and asymmetric profile construction and sampling.",
                BenchmarkCategory::Profiles,
                vec![
                    ParameterSpec::required("operation", ParameterKind::Text),
                    ParameterSpec::required("variant", ParameterKind::Text),
                    ParameterSpec::required("phase", ParameterKind::Text),
                ],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let operation = match crate::workloads::common::text(parameters, "operation", "") {
            "construct" => ProfileOperation::Construct,
            "sample" => ProfileOperation::Sample,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported trapezoidal operation {other:?}"
                )));
            }
        };
        let (velocity, acceleration, deceleration) =
            match crate::workloads::common::text(parameters, "variant", "") {
                "trapezoidal" => (0.1, 0.2, 0.2),
                "triangular" => (100.0, 0.2, 0.2),
                "asymmetric" => (0.1, 0.3, 0.1),
                other => {
                    return Err(BenchmarkError::new(format!(
                        "unsupported profile variant {other:?}"
                    )));
                }
            };
        let phase = crate::workloads::common::text(parameters, "phase", "cruise");
        let profile = TrapezoidalVelocityProfile::new(velocity, acceleration, deceleration)
            .map_err(profile_error)?;
        let elapsed = phase_time(&profile, phase)?;
        Ok(Box::new(PreparedTrapezoidalProfile {
            operation,
            profile,
            velocity,
            acceleration,
            deceleration,
            phase: phase.to_owned(),
            elapsed,
        }))
    }
}

struct PreparedTrapezoidalProfile {
    operation: ProfileOperation,
    profile: TrapezoidalVelocityProfile,
    velocity: Scalar,
    acceleration: Scalar,
    deceleration: Scalar,
    phase: String,
    elapsed: Duration,
}

impl PreparedWorkload for PreparedTrapezoidalProfile {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            ProfileOperation::Construct => {
                black_box(
                    TrapezoidalVelocityProfile::new(
                        self.velocity,
                        self.acceleration,
                        self.deceleration,
                    )
                    .map_err(profile_error)?,
                );
            }
            ProfileOperation::Sample => {
                black_box(self.profile.sample(self.elapsed).map_err(profile_error)?);
            }
        }
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let sample = self.profile.sample(self.elapsed).map_err(profile_error)?;
        if !(0.0..=1.0).contains(&sample.progress()) || !sample.progress().is_finite() {
            return Err(BenchmarkError::new("profile progress is invalid"));
        }
        for derivative in [sample.velocity(), sample.acceleration(), sample.jerk()]
            .into_iter()
            .flatten()
        {
            if !derivative.is_finite() {
                return Err(BenchmarkError::new("profile derivative is not finite"));
            }
        }
        let zero = self.profile.sample(Duration::ZERO).map_err(profile_error)?;
        let end = self
            .profile
            .sample(self.profile.duration())
            .map_err(profile_error)?;
        if zero.progress() != 0.0 || end.progress() != 1.0 {
            return Err(BenchmarkError::new("profile endpoints are not exact"));
        }
        if self.phase == "cruise" && self.profile.cruise_time() == 0.0 && self.velocity < 1.0 {
            return Err(BenchmarkError::new(
                "cruise phase is unavailable for this profile",
            ));
        }
        Ok(())
    }
}

impl BenchmarkWorkload for GeneratorWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "profiles.generator",
                1,
                "Trapezoidal profile generator",
                "Generates a normalized profile or rejects a configured jerk constraint.",
                BenchmarkCategory::Profiles,
                vec![
                    ParameterSpec::optional("jerk", ParameterKind::Boolean),
                    ParameterSpec::optional("variant", ParameterKind::Text),
                ],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let jerk = parameters.boolean("jerk").unwrap_or(false);
        let variant = crate::workloads::common::text(parameters, "variant", "trapezoidal");
        let (velocity, acceleration, deceleration) = match variant {
            "trapezoidal" => (0.1, 0.2, 0.2),
            "asymmetric" => (0.1, 0.3, 0.1),
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported generator variant {other:?}"
                )));
            }
        };
        let constraints = ProgressConstraints::new(
            Some(velocity),
            Some(acceleration),
            Some(deceleration),
            jerk.then_some(1.0),
        )
        .map_err(|error| BenchmarkError::new(error.to_string()))?;
        Ok(Box::new(PreparedGenerator {
            generator: TrapezoidalProfileGenerator,
            constraints,
            expect_rejection: jerk,
        }))
    }
}

struct PreparedGenerator {
    generator: TrapezoidalProfileGenerator,
    constraints: ProgressConstraints,
    expect_rejection: bool,
}

impl PreparedWorkload for PreparedGenerator {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.generator.generate(&self.constraints) {
            Ok(profile) => {
                if self.expect_rejection {
                    return Err(BenchmarkError::new(
                        "jerk-constrained trapezoidal generation unexpectedly succeeded",
                    ));
                }
                black_box(profile.duration());
            }
            Err(ProfileError::UnsupportedConstraint { parameter }) => {
                if !self.expect_rejection {
                    return Err(BenchmarkError::new(format!(
                        "generator unexpectedly rejected {parameter}"
                    )));
                }
                black_box(parameter);
            }
            Err(error) => return Err(profile_error(error)),
        }
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let result = self.generator.generate(&self.constraints);
        match (self.expect_rejection, result) {
            (true, Err(ProfileError::UnsupportedConstraint { .. })) => Ok(()),
            (false, Ok(profile)) if profile.duration() > Duration::ZERO => Ok(()),
            _ => Err(BenchmarkError::new(
                "generator verification did not match the expected outcome",
            )),
        }
    }
}

/// A smooth custom profile used by custom-profile workloads.
pub struct SinusoidalProfile {
    duration: Duration,
}

impl SinusoidalProfile {
    /**
     * Create a custom profile with a positive duration.
     */
    pub fn new(duration: Duration) -> Result<Self, ProfileError> {
        if duration.is_zero() {
            return Err(ProfileError::ZeroDuration);
        }
        Ok(Self { duration })
    }
}

impl MotionProfile for SinusoidalProfile {
    fn duration(&self) -> Duration {
        self.duration
    }

    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        if elapsed.is_zero() {
            return Ok(ProfileSample::new(0.0, Some(0.0), Some(0.0), None));
        }
        if elapsed == self.duration {
            return Ok(ProfileSample::new(1.0, Some(0.0), Some(0.0), None));
        }
        let total = self.duration.as_secs_f64();
        let time = elapsed.as_secs_f64();
        let angle = std::f64::consts::TAU * time / total;
        let progress = time / total - angle.sin() / std::f64::consts::TAU;
        let velocity = (1.0 - angle.cos()) / total;
        let acceleration = std::f64::consts::TAU / total * angle.sin() / total;
        Ok(ProfileSample::new(
            progress.clamp(0.0, 1.0),
            Some(velocity),
            Some(acceleration),
            Some(0.0),
        ))
    }
}

/// A custom generator implemented only through public SDK contracts.
pub struct SinusoidalGenerator;

impl boundless_sdk::MotionProfileGenerator for SinusoidalGenerator {
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        let velocity = constraints
            .max_velocity()
            .ok_or(ProfileError::InsufficientConstraint {
                parameter: "max_velocity",
            })?;
        let seconds = 1.0 / velocity;
        let nanos = (seconds * 1_000_000_000.0).ceil();
        if !nanos.is_finite() || nanos < 1.0 || nanos >= u64::MAX as f64 {
            return Err(ProfileError::UnrepresentableDuration);
        }
        Ok(Box::new(SinusoidalProfile::new(Duration::from_nanos(
            nanos as u64,
        ))?))
    }
}

fn phase_time(
    profile: &TrapezoidalVelocityProfile,
    phase: &str,
) -> Result<Duration, BenchmarkError> {
    let seconds = match phase {
        "accel" => profile.acceleration_time() * 0.5,
        "cruise" => {
            if profile.cruise_time() == 0.0 {
                profile.acceleration_time()
            } else {
                profile.acceleration_time() + profile.cruise_time() * 0.5
            }
        }
        "decel" => {
            profile.acceleration_time() + profile.cruise_time() + profile.deceleration_time() * 0.5
        }
        "boundary" => profile.acceleration_time(),
        other => {
            return Err(BenchmarkError::new(format!(
                "unsupported profile phase {other:?}"
            )));
        }
    };
    if !seconds.is_finite() || seconds < 0.0 {
        return Err(BenchmarkError::new("profile phase time is invalid"));
    }
    let nanos = (seconds * 1_000_000_000.0).round();
    Ok(Duration::from_nanos(nanos.min(u64::MAX as f64) as u64).min(profile.duration()))
}

fn profile_error(error: ProfileError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register profile workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(ConstantProfileWorkload)?;
    registry.register(TrapezoidalProfileWorkload)?;
    registry.register(GeneratorWorkload)?;
    Ok(())
}
