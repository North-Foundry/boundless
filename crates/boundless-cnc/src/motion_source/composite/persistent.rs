//! Production lifecycle for repeated planned and reactive runs.

use super::Composite;
use crate::{
    AxisOwnership, AxisOwnershipError, CycleContext, Execution, Limits, MotionOutput, MotionSource,
    cycle::{Action, MotionExecution, Sample, path_clock::Clock, reactive::Reactive},
};
use std::time::Duration;

type Pair = Composite<Clock, Reactive>;

/** The actor drains the single return slot before admitting another stream. */
struct Persistent {
    pair: Pair,
    limits: Limits,
}

impl Pair {
    /** Keep standalone composite lifecycles independent of controller retirement. */
    pub(crate) fn persistent(
        self,
        limits: Limits,
    ) -> impl MotionExecution<Start = <Pair as MotionExecution>::Start> {
        Persistent { pair: self, limits }
    }
}

impl MotionSource for Persistent {
    fn axis_ownership(&self, count: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        self.pair.axis_ownership(count)
    }

    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_> {
        self.pair.evaluate(context)
    }
}

impl MotionExecution for Persistent {
    type Start = <Pair as MotionExecution>::Start;

    fn status(&self) -> (Execution, Option<&'static str>) {
        self.pair.status()
    }

    fn admit(&mut self, input: &Self::Start, sample: &Sample) -> bool {
        let pair = &mut self.pair;
        if matches!(pair.state, Execution::Stopped | Execution::Completed) {
            // An update queued just before natural completion cannot reopen the run.
            if input.0.is_none() {
                return true;
            }
            let Ok(reactive) = pair.second.restart(self.limits, sample) else {
                pair.state = Execution::Faulted;
                pair.fault = Some("INVALID_REFERENCE");
                return false;
            };
            pair.first.reset();
            pair.second = reactive;
            pair.commands = sample.command;
            pair.state = Execution::Empty;
        }
        pair.admit(input, sample)
    }

    fn apply(&mut self, action: Action<Self::Start>, sample: &Sample) {
        self.pair.apply(action, sample);
    }

    fn prepare(&mut self, sample: &mut Sample, count: usize, period: Duration) {
        self.pair.prepare(sample, count, period);
    }

    fn settle(&mut self, sample: &Sample, count: usize, seconds: f64) {
        let pair = &mut self.pair;
        if !pair.state.active() {
            return;
        }
        let idle = pair.state == Execution::Running
            && pair.first.status().0 == Execution::Completed
            && pair.second.idle();
        pair.settle_pair(sample, count, seconds, idle);
        if pair.state == Execution::Completed {
            pair.second.close_stream();
        }
    }
}
