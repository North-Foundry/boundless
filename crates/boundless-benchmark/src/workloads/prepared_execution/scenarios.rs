//! Scenario timing, queue structure and expected lifecycle.

use std::time::Duration;

use boundless_sdk::{ExecutionCapacities, ExecutionState, PreparedOutcome};

use super::{Interface, common};
use crate::registry::{BenchmarkError, BenchmarkParameters, WorkloadSettings};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Case {
    Steady,
    Validated,
    Custom,
    PhaseBoundary,
    LinearBoundary,
    LineToArc,
    ArcToLine,
    Activation,
    Completion,
    GroupBoundary,
    Multiple,
    FinalCompletion,
    ValidationFailure,
    FaultReporting,
    EventCapacity,
    ProposalCapacity,
    RetirementCapacity,
    TransitionLimit,
    Reclaim,
}

pub(super) struct Scenario {
    pub(super) case: Case,
    pub(super) interface: Interface,
    pub(super) axis_count: usize,
    pub(super) tick: Duration,
    pub(super) velocity: bool,
}

impl Scenario {
    /**
     * Resolve the case and reject configurations that cannot isolate it.
     */
    pub(super) fn parse(
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Self, BenchmarkError> {
        let interface = Interface::parse(parameters)?;
        let case = match parameters.text("case") {
            Some("steady") => Case::Steady,
            Some("validated") => Case::Validated,
            Some("custom") => Case::Custom,
            Some("s_curve_phase") => Case::PhaseBoundary,
            Some("linear_boundary") => Case::LinearBoundary,
            Some("line_to_arc") => Case::LineToArc,
            Some("arc_to_line") => Case::ArcToLine,
            Some("activation") => Case::Activation,
            Some("completion") => Case::Completion,
            Some("group_boundary") => Case::GroupBoundary,
            Some("multiple") => Case::Multiple,
            Some("final_completion") => Case::FinalCompletion,
            Some("validation_failure") => Case::ValidationFailure,
            Some("fault_reporting") => Case::FaultReporting,
            Some("event_capacity") => Case::EventCapacity,
            Some("proposal_capacity") => Case::ProposalCapacity,
            Some("retirement_capacity") => Case::RetirementCapacity,
            Some("transition_limit") => Case::TransitionLimit,
            Some("reclaim") => Case::Reclaim,
            _ => return Err(BenchmarkError::new("unknown prepared execution case")),
        };
        let axis_count = common::axis_count(parameters)?;
        let tick = settings.tick();
        if !(8..=50_000_000).contains(&settings.logical_tick_ns) {
            return Err(BenchmarkError::new(
                "logical_tick_ns must be between 8 and 50000000",
            ));
        }
        let velocity = parameters.boolean("velocity").unwrap_or(true);
        if !velocity && (interface == Interface::Owned || case != Case::Steady) {
            return Err(BenchmarkError::new(
                "velocity can be disabled for prepared steady ticks",
            ));
        }
        if interface == Interface::Owned
            && (case.capacity_outcome().is_some()
                || matches!(case, Case::Reclaim | Case::ProposalCapacity))
        {
            return Err(BenchmarkError::new(
                "capacity limits and deferred reclamation require the prepared interface",
            ));
        }
        Ok(Self {
            case,
            interface,
            axis_count,
            tick,
            velocity,
        })
    }

    /**
     * Keep each capacity failure isolated from the other budgets.
     */
    pub(super) fn capacities(&self) -> ExecutionCapacities {
        ExecutionCapacities {
            events: if self.case == Case::EventCapacity {
                2
            } else {
                8
            },
            proposals: if self.case == Case::ProposalCapacity {
                1
            } else {
                2
            },
            retirements: if self.case == Case::RetirementCapacity {
                1
            } else {
                4
            },
            transitions: if self.case == Case::TransitionLimit {
                1
            } else {
                4
            },
            velocity: self.velocity,
        }
    }

    /**
     * Return the duration of a short segment and the preactivation offset into it.
     */
    pub(super) fn short_segment(&self) -> (Duration, Duration) {
        (self.tick / 2, self.tick / 4)
    }

    /**
     * Set the executor's elapsed time before the single measured operation.
     */
    pub(super) fn prelude(&self) -> Duration {
        match self.case {
            Case::Activation => Duration::ZERO,
            Case::GroupBoundary => {
                let (duration, elapsed) = self.short_segment();
                duration + elapsed
            }
            Case::PhaseBoundary => Duration::from_millis(100) - self.tick / 2,
            Case::LinearBoundary
            | Case::LineToArc
            | Case::ArcToLine
            | Case::Multiple
            | Case::FinalCompletion
            | Case::EventCapacity
            | Case::RetirementCapacity
            | Case::TransitionLimit
            | Case::Reclaim => self.short_segment().1,
            _ => self.tick,
        }
    }

    /**
     * Return the consumed budget committed in the measured call.
     */
    pub(super) fn consumed(&self) -> Duration {
        if self.case.fault_code().is_some() {
            Duration::ZERO
        } else if self.case.capacity_outcome().is_some()
            || matches!(self.case, Case::FinalCompletion | Case::Reclaim)
        {
            let (duration, elapsed) = self.short_segment();
            duration - elapsed
        } else {
            self.tick
        }
    }

    /**
     * Identify the expected post-operation lifecycle.
     */
    pub(super) fn state(&self) -> ExecutionState {
        if self.case.fault_code().is_some() {
            ExecutionState::Faulted
        } else if matches!(self.case, Case::FinalCompletion | Case::Reclaim) {
            ExecutionState::Completed
        } else {
            ExecutionState::Running
        }
    }

    /**
     * Return the queue indices of the active and next pending primitives after the call.
     */
    pub(super) fn queue(&self) -> (Option<usize>, usize) {
        match self.case {
            Case::Completion => (None, 1),
            Case::EventCapacity | Case::RetirementCapacity | Case::TransitionLimit => (None, 2),
            Case::FinalCompletion
            | Case::Reclaim
            | Case::ValidationFailure
            | Case::FaultReporting
            | Case::ProposalCapacity => (None, 0),
            Case::LinearBoundary | Case::LineToArc | Case::ArcToLine => (Some(1), 0),
            Case::GroupBoundary => (Some(2), 1),
            Case::Multiple => (Some(2), 0),
            _ => (Some(0), 0),
        }
    }
}

impl Case {
    /**
     * Resolve the expected partial-progress outcome for a bounded workspace.
     */
    pub(super) fn capacity_outcome(self) -> Option<PreparedOutcome> {
        match self {
            Self::EventCapacity => Some(PreparedOutcome::EventCapacity),
            Self::RetirementCapacity => Some(PreparedOutcome::RetirementCapacity),
            Self::TransitionLimit => Some(PreparedOutcome::TransitionLimit),
            _ => None,
        }
    }

    /**
     * Identify the exact expected standard or external diagnostic.
     */
    pub(super) fn fault_code(self) -> Option<&'static str> {
        match self {
            Self::ValidationFailure => Some("boundless.axis.position_limit"),
            Self::ProposalCapacity => Some("boundless.execution.proposal_capacity"),
            Self::FaultReporting => Some("benchmark.prepared_primitive_fault"),
            _ => None,
        }
    }
}
