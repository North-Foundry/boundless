//! Shared timing observations and untimed lifecycle verification for both interfaces.

use std::{hint::black_box, time::Duration};

use boundless_sdk::{
    CommandedVelocity, ExecutionError, ExecutionEvent, ExecutionSnapshot, ExecutionState,
    ExecutionStep, MotionExecutor, MotionFault, Position, PreparedEvent, PreparedOutcome,
    PreparedStep, PrimitiveId,
};

use super::Interface;
use super::fixtures::Fixture;
use super::scenarios::{Case, Scenario};
use super::{error, same_velocity};
use crate::registry::BenchmarkError;

pub(super) enum Tick<'step> {
    Owned(Result<ExecutionStep, ExecutionError>),
    Prepared(PreparedStep<'step>),
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) struct Accounting {
    outcome: PreparedOutcome,
    consumed: Duration,
    remaining: Duration,
    events: usize,
}

impl<'step> Tick<'step> {
    /**
     * Execute the public entry point and keep the result live until it is observed and dropped.
     */
    pub(super) fn invoke(
        executor: &'step mut MotionExecutor<'_>,
        scenario: &Scenario,
    ) -> Result<Self, BenchmarkError> {
        match scenario.interface {
            Interface::Owned => Ok(Self::Owned(executor.tick(scenario.tick))),
            Interface::Prepared => Ok(Self::Prepared(
                executor.tick_prepared(scenario.tick).map_err(error)?,
            )),
        }
    }

    /**
     * Record equal, allocation-free bookkeeping for each measured tick.
     */
    pub(super) fn accounting(&self) -> Result<Accounting, BenchmarkError> {
        Ok(match self {
            Self::Owned(result) => {
                let (step, outcome) = owned_step(black_box(result))?;
                Accounting {
                    outcome,
                    consumed: step.consumed_time(),
                    remaining: step.remaining_time(),
                    events: step.events().len(),
                }
            }
            Self::Prepared(step) => {
                let step = black_box(step);
                Accounting {
                    outcome: step.outcome(),
                    consumed: step.consumed_time(),
                    remaining: step.remaining_time(),
                    events: step.events().len(),
                }
            }
        })
    }

    /**
     * Borrow the observations used by untimed fixture verification.
     */
    fn view(&self) -> Result<View<'_>, BenchmarkError> {
        match self {
            Self::Owned(result) => {
                let (step, _) = owned_step(result)?;
                let fault = result.as_ref().err().and_then(ExecutionError::fault);
                Ok(View::from_owned(step.snapshot(), fault))
            }
            Self::Prepared(step) => Ok(View {
                position: step.commanded_position(),
                velocity: step.commanded_velocity(),
                progress: step.primitive_progress(),
                active: step.active_primitive(),
                active_name: step.active_primitive_name(),
                elapsed: step.primitive_elapsed_time(),
                pending: step.pending_count(),
                state: step.state(),
                time: step.execution_time(),
                fault: step.fault(),
            }),
        }
    }

    /**
     * Borrow one event with its primitive, timestamp and optional completion position.
     */
    fn event(&self, index: usize) -> Result<Event<'_>, BenchmarkError> {
        let event = match self {
            Self::Owned(result) => match &owned_step(result)?.0.events()[index] {
                ExecutionEvent::PrimitiveStarted {
                    primitive_id,
                    execution_time,
                    ..
                } => Event::new(Kind::Started, Some(*primitive_id), *execution_time, None),
                ExecutionEvent::PrimitiveCompleted {
                    primitive_id,
                    execution_time,
                    position,
                } => Event::new(
                    Kind::Completed,
                    Some(*primitive_id),
                    *execution_time,
                    Some(position),
                ),
                ExecutionEvent::PrimitiveFaulted {
                    primitive_id,
                    execution_time,
                } => Event::new(Kind::Faulted, Some(*primitive_id), *execution_time, None),
                ExecutionEvent::ExecutionCompleted { execution_time } => {
                    Event::new(Kind::ExecutionCompleted, None, *execution_time, None)
                }
            },
            Self::Prepared(step) => {
                let (kind, id, time) = match step.events()[index] {
                    PreparedEvent::PrimitiveStarted {
                        primitive_id,
                        execution_time,
                    } => (Kind::Started, Some(primitive_id), execution_time),
                    PreparedEvent::PrimitiveCompleted {
                        primitive_id,
                        execution_time,
                    } => (Kind::Completed, Some(primitive_id), execution_time),
                    PreparedEvent::PrimitiveFaulted {
                        primitive_id,
                        execution_time,
                    } => (Kind::Faulted, Some(primitive_id), execution_time),
                    PreparedEvent::ExecutionCompleted { execution_time } => {
                        (Kind::ExecutionCompleted, None, execution_time)
                    }
                };
                Event::new(kind, id, time, step.completion_position(index))
            }
        };
        Ok(event)
    }
}

/**
 * Unwrap a normal owned step or the partial step retained by a runtime fault.
 */
fn owned_step(
    result: &Result<ExecutionStep, ExecutionError>,
) -> Result<(&ExecutionStep, PreparedOutcome), BenchmarkError> {
    match result {
        Ok(step) => Ok((step, PreparedOutcome::Complete)),
        Err(ExecutionError::Faulted { step, .. }) => Ok((step, PreparedOutcome::Faulted)),
        Err(other) => Err(error(other)),
    }
}

struct View<'step> {
    position: &'step Position,
    velocity: Option<&'step CommandedVelocity>,
    progress: Option<f64>,
    active: Option<PrimitiveId>,
    active_name: Option<&'step str>,
    elapsed: Option<Duration>,
    pending: usize,
    state: ExecutionState,
    time: Duration,
    fault: Option<&'step MotionFault>,
}

impl<'step> View<'step> {
    /**
     * Borrow the legacy snapshot without constructing another one.
     */
    fn from_owned(snapshot: &'step ExecutionSnapshot, fault: Option<&'step MotionFault>) -> Self {
        Self {
            position: snapshot.commanded_position(),
            velocity: snapshot.commanded_velocity(),
            progress: snapshot.primitive_progress(),
            active: snapshot.active_primitive(),
            active_name: snapshot.active_primitive_name(),
            elapsed: snapshot.primitive_elapsed_time(),
            pending: snapshot.pending_count(),
            state: snapshot.state(),
            time: snapshot.execution_time(),
            fault,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Started,
    Completed,
    Faulted,
    ExecutionCompleted,
}

#[derive(Debug, PartialEq)]
struct Event<'step> {
    kind: Kind,
    id: Option<PrimitiveId>,
    time: Duration,
    position: Option<&'step Position>,
}

impl<'step> Event<'step> {
    /**
     * Record the event fields that both interfaces expose.
     */
    fn new(
        kind: Kind,
        id: Option<PrimitiveId>,
        time: Duration,
        position: Option<&'step Position>,
    ) -> Self {
        Self {
            kind,
            id,
            time,
            position,
        }
    }
}

/**
 * Prove that the case hits its intended state, event sequence and logical-time boundary.
 */
pub(super) fn verify_probe(
    scenario: &Scenario,
    fixture: &mut Fixture,
) -> Result<Accounting, BenchmarkError> {
    let events = expected_events(scenario, &fixture.ids, &fixture.endpoints);
    let step = Tick::invoke(&mut fixture.executor, scenario)?;
    let observed = step.accounting()?;
    let expected = Accounting {
        outcome: scenario.case.capacity_outcome().unwrap_or(
            if scenario.case.fault_code().is_some() {
                PreparedOutcome::Faulted
            } else {
                PreparedOutcome::Complete
            },
        ),
        consumed: scenario.consumed(),
        remaining: scenario.tick - scenario.consumed(),
        events: events.len(),
    };
    let view = step.view()?;
    let (active, pending) = scenario.queue();
    let expected_name = active.map(|_| {
        if scenario.case == Case::Custom {
            "benchmark prepared extension"
        } else {
            "timed movement"
        }
    });
    let time = scenario.prelude() + scenario.consumed();
    if observed != expected
        || view.position != &fixture.expected_position
        || view.progress != fixture.expected_progress
        || !same_velocity(view.velocity, fixture.expected_velocity.as_ref())
        || view.elapsed != fixture.expected_elapsed
        || view.active != active.map(|index| fixture.ids[index])
        || view.active_name != expected_name
        || view.pending != pending
        || view.state != scenario.state()
        || view.time != time
    {
        return Err(BenchmarkError::new(format!(
            "executor probe disagrees with expected state, position, diagnostics or tick accounting (state {:?}, time {:?}, outcome {:?})",
            view.state, view.time, observed.outcome,
        )));
    }
    for (index, expected) in events.iter().enumerate() {
        let actual = step.event(index)?;
        if &actual != expected {
            return Err(BenchmarkError::new(format!(
                "event {index}: expected {expected:?}, observed {actual:?}"
            )));
        }
    }
    let valid_fault = match scenario.case.fault_code() {
        Some(code) => view.fault.is_some_and(|fault| {
            fault.code.as_str() == code
                && fault.primitive_id == Some(fixture.ids[0])
                && fault.execution_time == time
                && (scenario.case != Case::ValidationFailure
                    || fault.details.position_violation().is_some())
        }),
        None => view.fault.is_none(),
    };
    if !valid_fault {
        return Err(BenchmarkError::new(
            "probe fault has unexpected identity, code or details",
        ));
    }
    Ok(observed)
}

/**
 * Derive exact event identities and timestamps from the known fixture schedule.
 */
fn expected_events<'step>(
    scenario: &Scenario,
    ids: &[PrimitiveId],
    endpoints: &'step [Position],
) -> Vec<Event<'step>> {
    let (short, _) = scenario.short_segment();
    let started = |index: usize, time| Event::new(Kind::Started, Some(ids[index]), time, None);
    let completed = |index: usize, time| {
        Event::new(
            Kind::Completed,
            Some(ids[index]),
            time,
            Some(&endpoints[index]),
        )
    };
    match scenario.case {
        Case::Activation => vec![started(0, Duration::ZERO)],
        Case::Completion => vec![completed(0, scenario.tick * 2)],
        Case::LinearBoundary | Case::LineToArc | Case::ArcToLine => {
            vec![completed(0, short), started(1, short)]
        }
        Case::GroupBoundary => vec![completed(1, short * 2), started(2, short * 2)],
        Case::Multiple => vec![
            completed(0, short),
            started(1, short),
            completed(1, short * 2),
            started(2, short * 2),
        ],
        Case::FinalCompletion | Case::Reclaim => vec![
            completed(0, short),
            Event::new(Kind::ExecutionCompleted, None, short, None),
        ],
        Case::ValidationFailure | Case::FaultReporting | Case::ProposalCapacity => {
            vec![Event::new(
                Kind::Faulted,
                Some(ids[0]),
                scenario.prelude(),
                None,
            )]
        }
        Case::EventCapacity | Case::RetirementCapacity | Case::TransitionLimit => {
            vec![completed(0, short)]
        }
        _ => Vec::new(),
    }
}
