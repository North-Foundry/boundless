//! One isolated tick per fixture, or a separately measured retirement drain.

use std::{hint::black_box, sync::OnceLock};

use boundless_sdk::MotionExecutor;

use super::fixtures;
use super::observation::{Accounting, Tick, verify_probe};
use super::scenarios::{Case, Scenario};
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadDetails, WorkloadSettings,
};

// Each executor contains at most four movements. The same pool is used for
// warm-up and measurement and is discarded before preparing another repetition.
const MAX_FIXTURES: u64 = 4096;

pub(super) struct ExecutionWorkload;

impl BenchmarkWorkload for ExecutionWorkload {
    /**
     * Describe independent single ticks and deferred reclamation for the selected interface.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "execution.prepared_cycle",
                1,
                "Motion executor cycle",
                "Measures one owned or prepared tick, or one deferred reclamation outside the cycle.",
                BenchmarkCategory::Execution,
                vec![
                    ParameterSpec::required("interface", ParameterKind::Text),
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("case", ParameterKind::Text),
                    ParameterSpec::optional("velocity", ParameterKind::Boolean),
                ],
            )
        })
    }

    /**
     * Prepare bounded independent fixtures and verify a representative tick outside measurement.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let scenario = Scenario::parse(parameters, settings)?;
        let count = settings.planned_operations();
        if !(1..=MAX_FIXTURES).contains(&count) {
            return Err(BenchmarkError::new(
                "warm-up plus measured operations must be between 1 and 4096 per repetition",
            ));
        }
        let mut probe = fixtures::build(&scenario)?;
        let expected = verify_probe(&scenario, &mut probe)?;
        let reclaim = scenario.case == Case::Reclaim;
        if reclaim
            && (probe.executor.reclaim_retired() != 1 || probe.executor.reclaim_retired() != 0)
        {
            return Err(BenchmarkError::new(
                "probe did not retire exactly one completed primitive",
            ));
        }

        let mut pool = Vec::with_capacity(count as usize);
        for _ in 0..count {
            let mut executor = fixtures::build(&scenario)?.executor;
            if reclaim {
                // Commit the final tick before measuring destruction of its retired primitive.
                let step = Tick::invoke(&mut executor, &scenario)?;
                if step.accounting()? != expected {
                    return Err(BenchmarkError::new(
                        "reclamation fixture did not finish its setup tick",
                    ));
                }
            }
            pool.push(Entry {
                executor,
                observation: None,
            });
        }
        Ok(Box::new(PreparedExecution {
            scenario,
            pool,
            expected,
            next: 0,
        }))
    }
}

struct Entry {
    executor: MotionExecutor<'static>,
    observation: Option<Observation>,
}

#[derive(PartialEq, Eq)]
enum Observation {
    Tick(Accounting),
    Reclaimed(usize),
}

struct PreparedExecution {
    scenario: Scenario,
    pool: Vec<Entry>,
    expected: Accounting,
    next: usize,
}

impl PreparedWorkload for PreparedExecution {
    /**
     * Measure the isolated call and include destruction of any owned tick output.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let entry = self
            .pool
            .get_mut(self.next)
            .ok_or_else(|| BenchmarkError::new("executor pool exhausted"))?;
        let observation = if self.scenario.case == Case::Reclaim {
            Observation::Reclaimed(black_box(entry.executor.reclaim_retired()))
        } else {
            let step = Tick::invoke(&mut entry.executor, &self.scenario)?;
            Observation::Tick(step.accounting()?)
        };
        entry.observation = Some(observation);
        self.next += 1;
        Ok(())
    }

    /**
     * Check every measured operation's accounting and final executor state outside measurement.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let expected = if self.scenario.case == Case::Reclaim {
            Observation::Reclaimed(1)
        } else {
            Observation::Tick(self.expected)
        };
        for entry in &self.pool[..self.next] {
            if entry.observation.as_ref() != Some(&expected)
                || entry.executor.state() != self.scenario.state()
                || entry.executor.pending_count() != self.scenario.queue().1
                || entry.executor.fault().map(|fault| fault.code.as_str())
                    != self.scenario.case.fault_code()
            {
                return Err(BenchmarkError::new(
                    "measured operation differs from its verified probe",
                ));
            }
        }
        Ok(())
    }

    /**
     * Report committed logical motion time, including partial budget consumption.
     */
    fn motion_duration_per_operation_ns(&self) -> Option<u64> {
        (self.scenario.case != Case::Reclaim).then(|| self.scenario.consumed().as_nanos() as u64)
    }

    /**
     * Explain which work and output destruction are included in the operation.
     */
    fn details(&self) -> Option<WorkloadDetails> {
        let note = match self.scenario.case {
            Case::FaultReporting => {
                "Includes construction and propagation of a deliberately allocating application diagnostic."
            }
            Case::Reclaim => {
                "Drains one retired owned timed movement per call. The completing tick is outside measurement."
            }
            _ => {
                "One tick from a prebuilt executor. Owned output destruction is included. Prepared reclamation is outside the tick."
            }
        };
        Some(WorkloadDetails {
            note: Some(note.to_owned()),
            ..WorkloadDetails::default()
        })
    }
}
