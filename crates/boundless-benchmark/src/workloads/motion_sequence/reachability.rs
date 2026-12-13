//! Isolated directional bounds for a normalized unit-distance movement.

use std::{hint::black_box, sync::OnceLock};

use boundless_sdk::{MotionLaw, ProgressConstraints, Scalar};

use super::law::{Law, profile_error};
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

struct StandardLawReachability;

#[derive(Clone, Copy)]
enum Direction {
    Forward,
    Backward,
}

impl BenchmarkWorkload for StandardLawReachability {
    /**
     * Describe directional propagation, capped transitions, and numerical scales.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "planning.standard_law_reachability",
                1,
                "Standard motion law reachability",
                "Evaluates one forward or backward bound on an asymmetric unit-distance move.",
                BenchmarkCategory::Planning,
                vec![
                    Law::parameter(),
                    ParameterSpec::required("direction", ParameterKind::Text),
                    ParameterSpec::required("case", ParameterKind::Text),
                    ParameterSpec::required("scale", ParameterKind::Text),
                ],
            )
        })
    }

    /**
     * Scale derivatives with reciprocal time and resolve the known boundary.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let direction = match parameters.text("direction") {
            Some("forward") => Direction::Forward,
            Some("backward") => Direction::Backward,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported reachability direction {other:?}"
                )));
            }
        };
        let degenerate = match parameters.text("case") {
            Some("interior") => false,
            Some("at_cap") => true,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported reachability case {other:?}"
                )));
            }
        };
        let scale: Scalar = match parameters.text("scale") {
            Some("slow") => 0.01,
            Some("nominal") => 1.0,
            Some("fast") => 100.0,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported reachability scale {other:?}"
                )));
            }
        };
        let law = Law::from_parameters(parameters)?;
        let implementation = law.implementation();
        let cap = if degenerate { scale } else { 10.0 * scale };
        let acceleration = 4.0 * scale.powi(2);
        let deceleration = 9.0 * scale.powi(2);
        let constraints = law.constraints(cap, acceleration, deceleration, 8.0 * scale.powi(3))?;
        let domain = implementation
            .propagation_limit(&constraints)
            .map_err(profile_error)?;
        let known_speed = if degenerate { domain } else { 0.75 * scale };
        Ok(Box::new(PreparedReachability {
            law: implementation,
            constraints,
            direction,
            known_speed,
            domain,
            degenerate,
            acceleration: match direction {
                Direction::Forward => acceleration,
                Direction::Backward => deceleration,
            },
        }))
    }
}

struct PreparedReachability {
    law: &'static dyn MotionLaw,
    constraints: ProgressConstraints,
    direction: Direction,
    known_speed: Scalar,
    domain: Scalar,
    degenerate: bool,
    acceleration: Scalar,
}

impl PreparedReachability {
    /**
     * Query one bound through the selected public law.
     */
    fn bound(&self) -> Result<Scalar, BenchmarkError> {
        match self.direction {
            Direction::Forward => self.law.reachable_exit(&self.constraints, self.known_speed),
            Direction::Backward => self
                .law
                .reachable_entry(&self.constraints, self.known_speed),
        }
        .map_err(profile_error)
    }
}

impl PreparedWorkload for PreparedReachability {
    /**
     * Measure reachability without generation or path preparation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        black_box(self.bound()?);
        Ok(())
    }

    /**
     * Require a conservative bound using the continuous minimum transition
     * distance. Discrete feasibility remains the law's responsibility.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let bound = self.bound()?;
        if !bound.is_finite()
            || bound < self.known_speed
            || bound > self.domain
            || self.degenerate != (bound == self.known_speed)
        {
            return Err(BenchmarkError::new(format!(
                "reachability returned {bound} for known speed {} and propagation cap {}",
                self.known_speed, self.domain
            )));
        }
        let increase = bound - self.known_speed;
        let seconds = match self.constraints.max_jerk() {
            Some(jerk) if increase <= self.acceleration * (self.acceleration / jerk) => {
                2.0 * (increase / jerk).sqrt()
            }
            Some(jerk) => increase / self.acceleration + self.acceleration / jerk,
            None => increase / self.acceleration,
        };
        let distance = self.known_speed.midpoint(bound) * seconds;
        if distance > 1.0 + 16.0 * Scalar::EPSILON {
            return Err(BenchmarkError::new(format!(
                "reachability transition covers {distance} progress units"
            )));
        }
        Ok(())
    }
}

/**
 * Register the isolated directional reachability workload.
 */
pub(super) fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(StandardLawReachability)
}
