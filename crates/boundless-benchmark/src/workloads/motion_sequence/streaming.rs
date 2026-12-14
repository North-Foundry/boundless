//! Historical worker coverage of incremental selection and final publication.

use std::{hint::black_box, sync::OnceLock};

use boundless_sdk::{ExecutionCapacities, MotionExecutor, StreamingConfig, StreamingPlanner};
use boundless_standard::{FixedWindow, ForwardBackwardLookAhead};

use super::{law::Law, support::SequenceFixture};
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

pub(super) struct StreamingWorkload;

impl BenchmarkWorkload for StreamingWorkload {
    /**
     * Version the complete setup, micro-batched selection and publication operation.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "planning.streaming_publication",
                1,
                "Streaming selection and publication",
                "Build a stream, incrementally select velocities and publish one complete stopping continuation.",
                BenchmarkCategory::Planning,
                vec![
                    Law::parameter(),
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("segment_count", ParameterKind::Integer),
                    ParameterSpec::required("microbatch", ParameterKind::Integer),
                ],
            )
        })
    }

    /**
     * Prepare the connected input outside measurement.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let law = Law::from_parameters(parameters)?;
        let fixture = SequenceFixture::for_law(parameters, law)?;
        let microbatch = parameters
            .integer("microbatch")
            .and_then(|n| usize::try_from(n).ok())
            .filter(|n| (1..=fixture.blocks.len()).contains(n))
            .ok_or_else(|| BenchmarkError::new("microbatch must be within the window"))?;
        Ok(Box::new(PreparedStream {
            fixture,
            law,
            microbatch,
        }))
    }
}

struct PreparedStream {
    fixture: SequenceFixture,
    law: Law,
    microbatch: usize,
}

impl PreparedStream {
    /**
     * Include session construction and cloning the prepared input in each operation.
     */
    fn run(&self) -> Result<StreamingPlanner<'_>, BenchmarkError> {
        let fixture = &self.fixture;
        let mut stream = StreamingPlanner::new(
            MotionExecutor::new(fixture.start.clone()).map_err(super::support::execution_error)?,
            &fixture.planner,
            &fixture.limits,
            self.law.implementation(),
            &ForwardBackwardLookAhead,
            &FixedWindow { blocks: 1 },
            StreamingConfig {
                capacity: fixture.blocks.len(),
                certification: true,
                execution: ExecutionCapacities {
                    events: 3,
                    proposals: 1,
                    retirements: 1,
                    transitions: 1,
                    velocity: true,
                },
            },
        )
        .map_err(stream_error)?;
        for chunk in fixture.blocks.chunks(self.microbatch) {
            for block in chunk {
                stream.push(block.clone()).map_err(stream_error)?;
            }
            stream.update().map_err(stream_error)?;
        }
        stream.finish().map_err(stream_error)?;
        stream.service().map_err(stream_error)?;
        Ok(stream)
    }
}

impl PreparedWorkload for PreparedStream {
    /**
     * Time one complete build and drop, excluding interpolation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        black_box(self.run()?);
        Ok(())
    }

    /**
     * Require batch equivalence and one fit per source outside the timed interval.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let stream = self.run()?;
        let batch = self
            .fixture
            .plan_with_law(self.law.implementation(), &ForwardBackwardLookAhead)?;
        if !stream.velocities().iter().eq(batch.boundary_velocities())
            || stream.stats().generated_profiles != self.fixture.blocks.len() as u64
            || batch.movements().iter().enumerate().any(|(i, m)| {
                stream
                    .movement(i)
                    .is_none_or(|s| s.duration() != m.duration())
            })
        {
            return Err(BenchmarkError::new("stream and batch results differ"));
        }
        Ok(())
    }
}

/**
 * Preserve the public failure message in the historical worker.
 */
fn stream_error(error: boundless_sdk::StreamingError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}
