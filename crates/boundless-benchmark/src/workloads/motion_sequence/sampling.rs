//! Allocation-free temporal sampling and phase-boundary observations.

use std::{hint::black_box, sync::OnceLock, time::Duration};

use boundless_sdk::{MotionProfile, ProfileSample, Scalar};

use super::law::{Law, profile_error};
use super::profile_cases::ProfileCase;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

struct StandardLawSampling;

#[derive(Clone, Copy)]
enum SamplingMode {
    Position,
    Velocity,
    Acceleration,
    Jerk,
    PhaseBoundary,
}

impl BenchmarkWorkload for StandardLawSampling {
    /**
     * Describe sampling one normalized component or straddling a phase change.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| WorkloadDescriptor::new(
            "profiles.standard_law_sampling",
            1,
            "Standard motion law profile sampling",
            "Samples an existing normalized profile once, or twice across the first phase boundary.",
            BenchmarkCategory::Profiles,
            vec![Law::parameter(), ParameterSpec::required("mode", ParameterKind::Text)],
        ))
    }

    /**
     * Build the profile and find any phase transition before measurement.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let mode = match parameters.text("mode") {
            Some("position") => SamplingMode::Position,
            Some("velocity") => SamplingMode::Velocity,
            Some("acceleration") => SamplingMode::Acceleration,
            Some("jerk") => SamplingMode::Jerk,
            Some("phase_boundary") => SamplingMode::PhaseBoundary,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported sampling mode {other:?}"
                )));
            }
        };
        let law = Law::from_parameters(parameters)?;
        let case = ProfileCase::full(law)?;
        let profile = case.generate(law.implementation())?;
        let (elapsed, after) = if matches!(mode, SamplingMode::PhaseBoundary) {
            let (before, after) = bracket_phase_boundary(profile.as_ref(), law)?;
            (before, Some(after))
        } else {
            (Duration::from_millis(50), None)
        };
        Ok(Box::new(PreparedSampling {
            law,
            profile,
            mode,
            elapsed,
            after,
            case,
        }))
    }
}

struct PreparedSampling {
    law: Law,
    profile: Box<dyn MotionProfile>,
    mode: SamplingMode,
    elapsed: Duration,
    after: Option<Duration>,
    case: ProfileCase,
}

impl PreparedWorkload for PreparedSampling {
    /**
     * Evaluate the public sample API with no generation or output allocation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let sample = self
            .profile
            .sample(black_box(self.elapsed))
            .map_err(profile_error)?;
        if let Some(after) = self.after {
            let subsequent = self
                .profile
                .sample(black_box(after))
                .map_err(profile_error)?;
            black_box((sample, subsequent));
        } else {
            black_box(component(sample, self.mode));
        }
        Ok(())
    }

    /**
     * Check available derivatives, sampled limits and both sides of any phase change.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        self.case.verify(self.profile.as_ref())?;
        let sample = self.profile.sample(self.elapsed).map_err(profile_error)?;
        if let Some(after) = self.after {
            let subsequent = self.profile.sample(after).map_err(profile_error)?;
            if !initial_phase(sample, self.law)
                || initial_phase(subsequent, self.law)
                || subsequent.progress() <= sample.progress()
            {
                return Err(BenchmarkError::new(
                    "samples do not straddle the first phase change",
                ));
            }
            if self.law == Law::SCurve {
                let acceleration_change = sample
                    .acceleration()
                    .zip(subsequent.acceleration())
                    .map(|(before, after)| (after - before).abs());
                let limit = self.case.constraints.max_jerk().unwrap_or_default()
                    * (after - self.elapsed).as_secs_f64();
                if acceleration_change.is_none_or(|delta| delta > limit + 16.0 * Scalar::EPSILON) {
                    return Err(BenchmarkError::new(
                        "S-curve acceleration jumps across the phase change",
                    ));
                }
            }
        } else if component(sample, self.mode).is_none_or(|value| !value.is_finite()) {
            return Err(BenchmarkError::new(
                "sampled component is unavailable or nonfinite",
            ));
        }
        Ok(())
    }
}

/**
 * Extract the requested normalized coordinate or derivative.
 */
fn component(sample: ProfileSample, mode: SamplingMode) -> Option<Scalar> {
    match mode {
        SamplingMode::Position => Some(sample.progress()),
        SamplingMode::Velocity => sample.velocity(),
        SamplingMode::Acceleration => sample.acceleration(),
        SamplingMode::Jerk => sample.jerk(),
        SamplingMode::PhaseBoundary => None,
    }
}

/**
 * Identify the opening positive jerk ramp or trapezoidal acceleration ramp.
 */
fn initial_phase(sample: ProfileSample, law: Law) -> bool {
    match law {
        Law::SCurve => sample.jerk().is_some_and(|jerk| jerk > 0.0),
        Law::Trapezoidal => sample
            .acceleration()
            .is_some_and(|acceleration| acceleration > 0.0),
    }
}

/**
 * Locate the first transition to nanosecond precision in the reference profile.
 * The first quarter contains only one transition out of the opening phase.
 */
fn bracket_phase_boundary(
    profile: &dyn MotionProfile,
    law: Law,
) -> Result<(Duration, Duration), BenchmarkError> {
    let mut before = 50_000_000;
    let mut after = u64::try_from(profile.duration().as_nanos() / 4)
        .map_err(|_| BenchmarkError::new("reference phase time exceeds the nanosecond range"))?;
    let is_initial = |nanoseconds| {
        profile
            .sample(Duration::from_nanos(nanoseconds))
            .map(|sample| initial_phase(sample, law))
            .map_err(profile_error)
    };
    if after <= before || !is_initial(before)? || is_initial(after)? {
        return Err(BenchmarkError::new(
            "reference profile lacks a bracketed first phase change",
        ));
    }
    while after - before > 1 {
        let midpoint = before + (after - before) / 2;
        if is_initial(midpoint)? {
            before = midpoint;
        } else {
            after = midpoint;
        }
    }
    // At an exact boundary a derivative can be unavailable. Sample the next
    // representable instant on the new phase's side.
    Ok((
        Duration::from_nanos(before),
        Duration::from_nanos(after + 1),
    ))
}

/**
 * Register the isolated profile sampling workload.
 */
pub(super) fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(StandardLawSampling)
}
