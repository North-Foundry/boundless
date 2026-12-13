//! One timed-movement sample, including the owned sample's destruction.

use std::{hint::black_box, sync::OnceLock, time::Duration};

use boundless_sdk::{MovementBuffer, TimedMovement};
use boundless_standard::TrapezoidalVelocityProfile;

use super::{Interface, affine_path, arc_path, common, error, s_curve_profile, same_velocity};
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

pub(super) struct SamplingWorkload;

impl BenchmarkWorkload for SamplingWorkload {
    /**
     * Describe paired sampling of the same axis space, geometry and profile.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "profiles.timed_movement_sampling",
                1,
                "Timed movement sampling",
                "Samples position, profile and commanded velocity from a prebuilt movement.",
                BenchmarkCategory::Profiles,
                vec![
                    ParameterSpec::required("interface", ParameterKind::Text),
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("case", ParameterKind::Text),
                ],
            )
        })
    }

    /**
     * Construct the geometry, profile and reusable output before either measurement.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let interface = Interface::parse(parameters)?;
        let space = common::axis_space(common::axis_count(parameters)?, "linear")?;
        let movement = match parameters.text("case") {
            Some("uniform") => TimedMovement::new(affine_path(&space, 0)?, Duration::from_secs(1)),
            Some("trapezoidal") => TimedMovement::with_profile(
                affine_path(&space, 0)?,
                TrapezoidalVelocityProfile::new(0.5, 1.0, 1.0).map_err(error)?,
            ),
            Some("s_curve") => TimedMovement::from_boxed_with_profile(
                Box::new(affine_path(&space, 0)?),
                s_curve_profile()?,
            ),
            Some("circular") => TimedMovement::new(arc_path(&space)?.1, Duration::from_secs(1)),
            _ => return Err(BenchmarkError::new("unknown timed movement sampling case")),
        }
        .map_err(error)?;
        let probe = movement.duration() / 128;
        let increment = movement.duration() / 32;
        Ok(Box::new(PreparedSampling {
            movement,
            buffer: if interface == Interface::Prepared {
                Some(MovementBuffer::new(&space).map_err(error)?)
            } else {
                None
            },
            probe,
            increment,
            next: 0,
        }))
    }
}

struct PreparedSampling {
    movement: TimedMovement,
    buffer: Option<MovementBuffer>,
    probe: Duration,
    increment: Duration,
    next: u32,
}

impl PreparedWorkload for PreparedSampling {
    /**
     * Sample one interior point and expose all returned observations to the optimizer barrier.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let elapsed = black_box(self.probe + self.increment * self.next);
        self.next = (self.next + 1) % 32;
        if let Some(buffer) = &mut self.buffer {
            let profile = self
                .movement
                .sample_into(elapsed, buffer, true)
                .map_err(error)?;
            black_box((&profile, buffer.position(), buffer.commanded_velocity()));
        } else {
            let sampled = self.movement.sample_at(elapsed).map_err(error)?;
            black_box((
                sampled.profile_sample(),
                sampled.position(),
                sampled.commanded_velocity(),
            ));
        }
        Ok(())
    }

    /**
     * Check every input in the repeated sequence and the last measured buffer output.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let mut reference_buffer =
            MovementBuffer::new(self.movement.axis_space()).map_err(error)?;
        for index in 0..32 {
            let elapsed = self.probe + self.increment * index;
            let expected = self.movement.sample_at(elapsed).map_err(error)?;
            let profile = self
                .movement
                .sample_into(elapsed, &mut reference_buffer, true)
                .map_err(error)?;
            if reference_buffer.position() != expected.position()
                || !same_velocity(
                    reference_buffer.commanded_velocity(),
                    expected.commanded_velocity(),
                )
                || &profile != expected.profile_sample()
                || !(0.0..1.0).contains(&profile.progress())
                || expected.commanded_velocity().is_none()
            {
                return Err(BenchmarkError::new("interior movement samples disagree"));
            }
            if index == (self.next + 31) % 32
                && let Some(measured) = &self.buffer
                && (measured.position() != expected.position()
                    || !same_velocity(measured.commanded_velocity(), expected.commanded_velocity()))
            {
                return Err(BenchmarkError::new(
                    "measured buffer differs from the owned sample",
                ));
            }
        }
        Ok(())
    }
}
