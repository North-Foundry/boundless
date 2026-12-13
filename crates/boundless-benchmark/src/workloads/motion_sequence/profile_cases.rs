//! Normalized profile-generation inputs and correctness checks.

use std::{hint::black_box, sync::OnceLock, time::Duration};

use boundless_sdk::{MotionLaw, MotionProfile, ProfileSample, ProgressConstraints, Scalar};

use super::law::{Law, profile_error};
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

struct StandardLawGeneration;

pub(super) struct ProfileCase {
    pub(super) constraints: ProgressConstraints,
    shape: ProfileShape,
    entry: Scalar,
    exit: Scalar,
}

#[derive(Clone, Copy)]
enum ProfileShape {
    Full,
    Reduced,
    Short,
    Nonzero,
    Quantized,
}

impl ProfileCase {
    /**
     * The normalized form of the 100 mm, 50 mm/s, seven-phase reference.
     */
    pub(super) fn full(law: Law) -> Result<Self, BenchmarkError> {
        Self::new(law, ProfileShape::Full)
    }

    /**
     * Prepare bounded normalized cases before timing. The reduced case reaches
     * the speed cap with triangular acceleration. The short case also loses
     * the cruise phase, and the quantized case preserves unequal endpoint speeds.
     */
    fn new(law: Law, shape: ProfileShape) -> Result<Self, BenchmarkError> {
        let (velocity, acceleration, deceleration, jerk, entry, exit) = match shape {
            ProfileShape::Full => (0.5, 1.0, 1.0, 10.0, 0.0, 0.0),
            ProfileShape::Reduced => (1.0, 100.0, 100.0, 10.0, 0.0, 0.0),
            ProfileShape::Short => (100.0, 100.0, 100.0, 1_000.0, 0.0, 0.0),
            ProfileShape::Nonzero => (0.5, 1.0, 1.0, 10.0, 0.2, 0.4),
            ProfileShape::Quantized => (0.55, 1.3, 1.1, 8.5, 0.2, 0.4),
        };
        Ok(Self {
            constraints: law.constraints(velocity, acceleration, deceleration, jerk)?,
            shape,
            entry,
            exit,
        })
    }

    /**
     * Exercise the rest and explicit-boundary public generation entry points.
     */
    pub(super) fn generate(
        &self,
        law: &dyn MotionLaw,
    ) -> Result<Box<dyn MotionProfile>, BenchmarkError> {
        match self.shape {
            ProfileShape::Full | ProfileShape::Reduced | ProfileShape::Short => {
                law.generate(&self.constraints)
            }
            ProfileShape::Nonzero | ProfileShape::Quantized => {
                law.generate_between(&self.constraints, self.entry, self.exit)
            }
        }
        .map_err(profile_error)
    }

    /**
     * Check exact endpoints, progression and sampled derivative limits outside
     * timing. Check phase families at analytical interior points away from joins.
     */
    pub(super) fn verify(&self, profile: &dyn MotionProfile) -> Result<(), BenchmarkError> {
        let elapsed = profile.duration();
        if elapsed.is_zero() {
            return Err(BenchmarkError::new("generated profile has zero duration"));
        }
        for (time, progress, velocity) in
            [(Duration::ZERO, 0.0, self.entry), (elapsed, 1.0, self.exit)]
        {
            let sample = profile.sample(time).map_err(profile_error)?;
            if sample.progress() != progress
                || sample.velocity() != Some(velocity)
                || (self.constraints.max_jerk().is_some() && sample.acceleration() != Some(0.0))
            {
                return Err(BenchmarkError::new(
                    "generated profile changed an endpoint state",
                ));
            }
        }
        let mut previous_progress = 0.0;
        for index in 1..64 {
            let sample = profile
                .sample((elapsed * index) / 64)
                .map_err(profile_error)?;
            boundless_sdk::validate_profile_sample(&sample).map_err(profile_error)?;
            if sample.progress() < previous_progress || !self.respects_limits(sample) {
                return Err(BenchmarkError::new(
                    "sampled profile exceeds its derivative limits or reverses",
                ));
            }
            previous_progress = sample.progress();
        }
        if self.constraints.max_jerk().is_some() {
            self.verify_phase_family(profile)?;
        }
        Ok(())
    }

    /**
     * Allow binary64 rounding in comparisons with derivative caps.
     */
    fn respects_limits(&self, sample: ProfileSample) -> bool {
        let within = |value: Option<Scalar>, limit: Option<Scalar>| {
            limit.is_none_or(|limit| {
                value.is_some_and(|value| value <= limit * (1.0 + 16.0 * Scalar::EPSILON))
            })
        };
        within(sample.velocity(), self.constraints.max_velocity())
            && within(sample.acceleration(), self.constraints.max_acceleration())
            && within(
                sample.acceleration().map(|value| -value),
                self.constraints.max_deceleration(),
            )
            && within(sample.jerk().map(Scalar::abs), self.constraints.max_jerk())
    }

    /**
     * Compare jerk signs at interior times from independent phase calculations.
     */
    fn verify_phase_family(&self, profile: &dyn MotionProfile) -> Result<(), BenchmarkError> {
        let short_ramp = (1.0_f64 / 2_000.0).cbrt();
        let points: &[(Scalar, i32)] = match self.shape {
            // Jerk ramps are 0.1 s, total accelerating and braking times are 0.6 s each.
            ProfileShape::Full => &[
                (0.05, 1),
                (0.30, 0),
                (0.55, -1),
                (1.30, 0),
                (2.05, -1),
                (2.30, 0),
                (2.55, 1),
            ],
            // Each ramp takes sqrt(1/10) s. Cruise begins at 0.632 s and ends at 1 s.
            ProfileShape::Reduced => &[(0.15, 1), (0.45, -1), (0.82, 0), (1.15, -1), (1.47, 1)],
            ProfileShape::Short => &[
                (0.5 * short_ramp, 1),
                (1.5 * short_ramp, -1),
                (2.5 * short_ramp, -1),
                (3.5 * short_ramp, 1),
            ],
            ProfileShape::Nonzero | ProfileShape::Quantized => &[],
        };
        for &(seconds, sign) in points {
            let jerk = profile
                .sample(Duration::from_secs_f64(seconds))
                .map_err(profile_error)?
                .jerk();
            let matches = match sign {
                1 => jerk.is_some_and(|value| value > 0.0),
                -1 => jerk.is_some_and(|value| value < 0.0),
                _ => jerk == Some(0.0),
            };
            if !matches {
                return Err(BenchmarkError::new(format!(
                    "unexpected jerk {jerk:?} at {seconds} s in reference profile"
                )));
            }
        }
        Ok(())
    }
}

impl BenchmarkWorkload for StandardLawGeneration {
    /**
     * Describe reproducible rest, nonzero and off-grid generation inputs.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "profiles.standard_law_generation",
                1,
                "Standard motion law profile generation",
                "Generates and drops a normalized rest or explicit-boundary profile.",
                BenchmarkCategory::Profiles,
                vec![
                    Law::parameter(),
                    ParameterSpec::required("case", ParameterKind::Text),
                ],
            )
        })
    }

    /**
     * Resolve the law and checked case without generating a profile.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let shape = match parameters.text("case") {
            Some("full") => ProfileShape::Full,
            Some("reduced") => ProfileShape::Reduced,
            Some("short") => ProfileShape::Short,
            Some("nonzero") => ProfileShape::Nonzero,
            Some("quantized") => ProfileShape::Quantized,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported profile case {other:?}"
                )));
            }
        };
        let law = Law::from_parameters(parameters)?;
        Ok(Box::new(PreparedGeneration {
            law: law.implementation(),
            case: ProfileCase::new(law, shape)?,
        }))
    }
}

struct PreparedGeneration {
    law: &'static dyn MotionLaw,
    case: ProfileCase,
}

impl PreparedWorkload for PreparedGeneration {
    /**
     * Measure production profile generation, including construction and destruction.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let profile = self.case.generate(self.law)?;
        black_box(profile.duration());
        Ok(())
    }

    /**
     * Verify the same deterministic inputs outside the measurement.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        self.case.verify(self.case.generate(self.law)?.as_ref())
    }
}

/**
 * Register the standard motion law generation workload.
 */
pub(super) fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(StandardLawGeneration)
}
