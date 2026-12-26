//! An activation failure after the planned child has taken its stream.

use super::*;
use crate::{AxisOwnershipError, CycleContext, MotionOutput, MotionSource, cycle::MotionExecution};

struct FailedStart(Execution);

impl MotionSource for FailedStart {
    /**
     * Reserve the second machine slot independently of the real clock.
     */
    fn axis_ownership(&self, count: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        AxisOwnership::new(count, &[1])
    }

    /**
     * No sample may be requested after failed activation.
     */
    fn evaluate(&mut self, _: CycleContext<'_>) -> MotionOutput<'_> {
        panic!("evaluated a failed child")
    }
}

impl MotionExecution for FailedStart {
    type Start = ();

    /**
     * Accept preflight and disclose failure only on activation.
     */
    fn status(&self) -> (Execution, Option<&'static str>) {
        (
            self.0,
            (self.0 == Execution::Faulted).then_some("ACTIVATION_FAILURE"),
        )
    }

    /**
     * Model an error that cannot be detected from the input.
     */
    fn apply(&mut self, action: Action<()>, _: &Sample) {
        assert!(matches!(action, Action::Start(())));
        self.0 = Execution::Faulted;
    }

    /**
     * Partial activation cannot authorize a command.
     */
    fn prepare(&mut self, _: &mut Sample, _: usize, _: Duration) {
        panic!("prepared a failed child")
    }

    /**
     * Failed startup cannot enter the normal feedback lifecycle.
     */
    fn settle(&mut self, _: &Sample, _: usize, _: f64) {
        panic!("settled a failed child")
    }
}

/**
 * The first child takes its full stream before its peer fails. The only
 * exchanged command must be the initial hold, and teardown must unblock
 * the real planner even without consumption of any path point.
 */
#[test]
fn second_activation_failure_releases_first_stream() {
    let (producer, stream) = blocked_producer();
    let terminal = stream.terminal.clone();
    let gate = Arc::downgrade(&producer.0);
    let sample = Sample::default();
    let pair = Composite::new(
        Clock::new(stream.ownership),
        FailedStart(Execution::Empty),
        &sample.command[..2],
        |_, _| true,
    )
    .unwrap();
    let (actions, incoming) = bounded(1);
    actions
        .try_send(Action::Start((Some(stream), Some(()))))
        .unwrap();
    let (reports, received) = bounded(2);
    let (permit, permits) = bounded(1);
    let (staged, _staging) = bounded(1);
    let (shutdown, released) = bounded(1);
    permit.try_send(()).unwrap();
    drop(permit);
    drop(producer);
    let outcome = cycle::drive::<false, _>(
        cycle::Owner(TestBus(shutdown)),
        sample.clone(),
        2,
        PERIOD,
        pair,
        incoming,
        reports,
        None,
        TestScheduler {
            permits,
            staged,
            ticks: 0,
        },
        |_| {},
    );
    assert_eq!(
        outcome,
        Err(crate::ShutdownError::Motion("ACTIVATION_FAILURE"))
    );
    let fault = received.try_recv().unwrap();
    assert_eq!(fault.state, Execution::Faulted);
    assert_eq!(fault.sample.cycles, 1);
    assert_eq!(fault.sample.command, sample.command);
    released.try_recv().unwrap();
    verify_retirement(terminal, gate);
}
