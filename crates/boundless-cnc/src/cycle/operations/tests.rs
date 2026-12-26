//! Exercise exact handoff exchanges without scheduler timing assumptions.

use super::*;
use crate::{DriveState, cycle::reactive::observation};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, TraversalConfig, TraversalItem,
    TraversalPath, TraversalSequence,
};

const PERIOD: Duration = Duration::from_millis(1);

/**
 * Use the same axis for consecutive sources and hold a second machine slot.
 */
fn fixture(operations: Vec<MotionOperation>) -> (Operations, Sample, observation::Reader) {
    let (mut run, sample, reader) = prepare_run(operations.into_iter());
    wait_for_message(&run);
    run.apply(Action::Start(()), &sample);
    (run, sample, reader)
}

/** Admit only the first entry so tests can control subsequent production and start. */
fn prepare_run(
    operations: impl ExactSizeIterator<Item = MotionOperation> + Send + 'static,
) -> (Operations, Sample, observation::Reader) {
    let runtime = Runtime::new(
        &["Y".into(), "X".into()],
        boundless_standard::dialects::standard,
    )
    .unwrap();
    prepare_with_runtime(operations, runtime, 4)
}

fn prepare_with_runtime(
    operations: impl ExactSizeIterator<Item = MotionOperation> + Send + 'static,
    runtime: Runtime,
    capacity: usize,
) -> (Operations, Sample, observation::Reader) {
    let axes = ["Y", "X"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let mut sample = Sample::default();
    for feedback in &mut sample.feedback[..2] {
        feedback.state = DriveState::Enabled;
    }
    sample.feedback[0].position = 7.;
    sample.command[0].position = 7.;
    sample.inputs = crate::ProcessInputs::new(crate::Channels {
        numeric: 1,
        ..Default::default()
    })
    .unwrap();
    sample
        .inputs
        .set_numeric(0, boundless_hal::Sample::Value(1.))
        .unwrap();
    let (publisher, reader) = observation::mixed(3);
    let limits = Limits {
        velocity: 4.,
        acceleration: 100.,
        jerk: 10000.,
        cycle: PERIOD,
    };
    let run = Operations::prepare(
        boundless_sdk::OperationStream::new(operations, 3),
        Box::new(|_| true),
        &axes,
        limits,
        &sample,
        publisher,
        Some(Arc::new(runtime)),
        capacity,
        None,
    )
    .unwrap();
    (run, sample, reader)
}

/** Synchronize outside logical ticks without consuming the next admission or EOF. */
fn wait_for_message(run: &Operations) {
    let mut ready = crossbeam_channel::Select::new();
    ready.recv(&run.pipeline.ready);
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    while run.pipeline.ready.is_empty() {
        ready.ready_deadline(deadline).unwrap();
    }
}

/**
 * Prepare repeated returns with distinct generation sizes at the same origin.
 */
fn traversal(count: usize) -> MotionOperation {
    traversal_at(count, 0.)
}
/** Build a traversal at the programmed origin. */
fn traversal_at(count: usize, start: f64) -> MotionOperation {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let path = TraversalPath::Line(
        LinearPath::new(
            space.position([start]).unwrap(),
            space.position([start + 0.01]).unwrap(),
        )
        .unwrap(),
    );
    let limits = AxisKinematicLimits::new(
        space,
        [AxisKinematicLimit::new(Some(4.), Some(100.), Some(100.), Some(10000.)).unwrap()],
    )
    .unwrap();
    let item = TraversalItem {
        path,
        config: TraversalConfig {
            channel: 0,
            max_duration: Duration::from_secs(1),
            max_advance_velocity: 2.,
            max_retract_velocity: 1.,
            return_velocity: 2.,
            periodic: None,
        },
    };
    MotionOperation::Traversal {
        sequence: TraversalSequence {
            items: vec![item; count],
        },
        limits,
    }
}

/**
 * Mirror one exchanged batch and check continuity of the held reference.
 */
fn tick(run: &mut Operations, sample: &mut Sample) {
    run.prepare(sample, 2, PERIOD);
    assert_eq!(
        sample.command[0],
        Setpoint {
            position: 7.,
            velocity: 0.
        }
    );
    for i in 0..2 {
        sample.feedback[i].position = sample.command[i].position;
        sample.feedback[i].velocity = sample.command[i].velocity;
    }
    run.settle(sample, 2, 0.001);
}

/**
 * Stop at either action opportunity between settled commands. A held boundary
 * must remain resumable without replaying the previous operation.
 */
#[test]
fn actions_precede_successor_activation() {
    for hold in [false, true] {
        for advance in [false, true] {
            let (mut run, mut sample, _reader) = fixture(vec![traversal(1), traversal(2)]);
            for _ in 0..1000 {
                tick(&mut run, &mut sample);
                if run.boundary.is_some() {
                    break;
                }
            }
            assert!(matches!(run.boundary, Some(Boundary::Confirm)));
            if advance {
                tick(&mut run, &mut sample);
            }
            run.apply(if hold { Action::Pause } else { Action::Stop }, &sample);
            for _ in 0..50 {
                tick(&mut run, &mut sample);
            }
            assert_eq!(run.current, 0);
            assert_eq!(run.operation_status().index, 0);
            assert_eq!(
                run.status().0,
                if hold {
                    Execution::Paused
                } else {
                    Execution::Stopped
                }
            );
            run.apply(Action::Resume, &sample);
            tick(&mut run, &mut sample);
            assert_eq!(run.current, usize::from(hold));
        }
    }
}

/**
 * Delay final feedback, then let it drift after confirmation. A mismatch
 * cannot be repaired by snapping to the programmed origin.
 */
#[test]
fn delayed_feedback_and_lost_reference_gate_handoffs() {
    let (mut run, mut sample, _reader) = fixture(vec![
        MotionOperation::Planned("G90 G01 X0.1 F60".into()),
        traversal_at(1, 0.1),
    ]);
    for _ in 0..1000 {
        run.prepare(&mut sample, 2, PERIOD);
        run.settle(&sample, 2, 0.001);
    }
    assert_eq!(sample.command[1].position, 0.1);
    assert!(run.boundary.is_none());
    tick(&mut run, &mut sample);
    assert!(matches!(run.boundary, Some(Boundary::Confirm)));
    tick(&mut run, &mut sample);
    sample.feedback[1].position += 0.01;
    run.prepare(&mut sample, 2, PERIOD);
    assert_eq!(
        run.status(),
        (Execution::Faulted, Some("UNSETTLED_REFERENCE"))
    );
    assert_eq!(run.current, 0);
    assert_eq!(run.operation_status().index, 0);
}

/**
 * Reject all intermediate reports for many consecutive traversals. Reusing
 * slots must preserve the latest generation without leaking old item flags.
 */
#[test]
fn stress_rejected_reports_across_traversal_generations() {
    let (mut run, mut sample, reader) = fixture((0..256).map(|i| traversal(1 + i % 3)).collect());
    assert!(run.ownership.indices().eq([0, 1]));
    for _ in 0..250_000 {
        // Count traversal exchanges independently of planner scheduling.
        if matches!(run.boundary, Some(Boundary::Advance)) {
            wait_for_message(&run);
        }
        tick(&mut run, &mut sample);
        let publisher = run.traversal_publisher().unwrap();
        let changes = publisher.take();
        publisher.restore(changes);
        if run.status().0 == Execution::Completed {
            break;
        }
    }
    assert_eq!(run.status(), (Execution::Completed, None));
    reader.publish(run.traversal_publisher().unwrap().take(), None);
    let status = reader.snapshot.lock().unwrap();
    assert_eq!(status.operation.unwrap().index, 255);
    let traversal = status.traversal.as_ref().unwrap();
    assert_eq!(traversal.items.len(), 1);
    assert_eq!(traversal.completed, 1);
    assert_eq!(traversal.items[0].attempts, 1);
}

/** Pause the planner before the second declaration and again before EOF. */
struct GatedSource {
    operations: std::vec::IntoIter<MotionOperation>,
    gate: crossbeam_channel::Receiver<()>,
}

impl Iterator for GatedSource {
    type Item = MotionOperation;

    /** A dropped test sender must also release the planner during unwinding. */
    fn next(&mut self) -> Option<Self::Item> {
        if self.operations.len() < 2 {
            self.gate.recv_timeout(Duration::from_secs(5)).ok()?;
        }
        self.operations.next()
    }

    /** Preserve the raw declaration count without polling the gate. */
    fn size_hint(&self) -> (usize, Option<usize>) {
        self.operations.size_hint()
    }
}

impl ExactSizeIterator for GatedSource {}

/**
 * An empty queue holds the settled command both before the successor and
 * after the final child. Only the producer's explicit End completes the run.
 */
#[test]
fn delayed_successor_and_delayed_eof_hold_the_settled_reference() {
    let (gate_sender, gate) = crossbeam_channel::bounded(0);
    let (mut run, mut sample, _reader) = prepare_run(GatedSource {
        operations: vec![traversal(1), traversal(2)].into_iter(),
        gate,
    });
    // Drop the sender before the pipeline joins if an assertion fails.
    let release = gate_sender;
    run.apply(Action::Start(()), &sample);
    for index in 0..2 {
        for _ in 0..1000 {
            tick(&mut run, &mut sample);
            if matches!(run.boundary, Some(Boundary::Confirm)) {
                break;
            }
        }
        assert!(matches!(run.boundary, Some(Boundary::Confirm)));
        let settled = sample.command;
        for _ in 0..64 {
            tick(&mut run, &mut sample);
            assert_eq!(sample.command, settled);
            assert_eq!(run.status(), (Execution::Running, None));
            assert_eq!(run.operation_status().state, Execution::Completed);
            assert_eq!(run.current, index);
            assert_eq!(sample.underruns, 0);
        }
        assert!(run.entry.is_none());
        assert!(matches!(run.boundary, Some(Boundary::Advance)));
        release.send_timeout((), Duration::from_secs(5)).unwrap();
        wait_for_message(&run);
        tick(&mut run, &mut sample);
        if index == 0 {
            assert_eq!(run.current, 1);
            assert_eq!(run.status(), (Execution::Running, None));
        } else {
            assert_eq!(run.status(), (Execution::Completed, None));
            assert_eq!(sample.command, settled);
        }
    }
}

/**
 * Starve an already moving planned child with a live producer and a queued
 * traversal. The braking reserve must settle the machine before faulting.
 */
#[test]
fn active_planned_starvation_brakes_without_activating_successor() {
    use crate::{cycle::path_clock::Clock, producer::Stream, ramp::Ramp};
    use crossbeam_channel::bounded;

    let (mut run, mut sample, _reader) = prepare_run(
        vec![
            MotionOperation::Planned("G90 G01 X0.1 F60".into()),
            traversal_at(1, 0.1),
        ]
        .into_iter(),
    );
    wait_for_message(&run);
    let (sender, points) = bounded(128);
    let (pending, terminal) = bounded(1);
    for i in 1..=128 {
        let mut point = [0.; MAX_AXES];
        point[0] = 7.;
        point[1] = f64::from(i) * 0.001;
        sender.send(point).unwrap();
    }
    let stream = Stream {
        ownership: run.ownership,
        points,
        terminal,
        ramp: Ramp::new(20),
    };
    let entry = run.entry.as_mut().unwrap();
    assert!(matches!(entry.source, Source::Planned(_)));
    entry.source = Source::Planned(Box::new((Clock::new(run.ownership), Some(stream))));
    run.apply(Action::Start(()), &sample);
    let mut cruising = false;
    let mut braking = false;
    let mut previous = 0.;
    for _ in 0..200 {
        tick(&mut run, &mut sample);
        let velocity = sample.command[1].velocity;
        let (state, fault) = run.status();
        assert_eq!(run.current, 0);
        assert!(run.boundary.is_none());

        cruising |= (velocity - 1.).abs() < 1e-8;
        if state == Execution::Stopping {
            assert_eq!(fault, Some("MOTION_UNDERRUN"));
            assert!(velocity >= 0. && velocity <= previous);
            assert!(previous - velocity < 0.051);
            braking |= velocity > 0. && velocity < previous;
        }
        previous = velocity;
        if state == Execution::Faulted {
            break;
        }
    }
    assert!(cruising && braking);
    assert_eq!(run.status(), (Execution::Faulted, Some("MOTION_UNDERRUN")));
    assert_eq!(sample.underruns, 1);
    assert_eq!(sample.command[1].velocity, 0.);
    assert!(sample.command[1].position < 0.128);
    assert!(!run.pipeline.ready.is_empty());
    drop((sender, pending));
}

/** The producer releases a finished clock while the next source is still live. */
#[test]
fn completed_stream_is_reclaimed_before_shutdown() {
    let (mut run, mut sample, _reader) = prepare_run(
        vec![
            MotionOperation::Planned("G90 G01 X0.1 F60".into()),
            traversal_at(1, 0.1),
        ]
        .into_iter(),
    );
    wait_for_message(&run);
    let Source::Planned(pair) = &mut run.entry.as_mut().unwrap().source else {
        unreachable!()
    };
    // A disconnected point sender proves the clock no longer owns its receiver.
    let stream = pair.1.as_mut().unwrap();
    let (sender, receiver) = crossbeam_channel::bounded(256);
    for point in stream.points.try_iter() {
        sender.try_send(point).unwrap();
    }
    stream.points = receiver;
    run.apply(Action::Start(()), &sample);
    for _ in 0..1000 {
        tick(&mut run, &mut sample);
        if run.current == 1 {
            break;
        }
    }
    assert_eq!(run.current, 1);
    assert_eq!(run.status(), (Execution::Running, None));
    // No receiver drains this channel after handoff. A retained entry would
    // fill the channel and time out while the machine waits on source two.
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    for _ in 0..=256 {
        match sender.send_deadline([0.; MAX_AXES], deadline) {
            Err(crossbeam_channel::SendTimeoutError::Disconnected(_)) => return,
            Err(_) => panic!("completed clock retained until shutdown"),
            Ok(()) => {}
        }
    }
    unreachable!();
}

/** Inspect the actual sample FIFO while the macro still holds execution. */
#[test]
fn continue_fills_the_next_clock_before_acknowledgement() {
    use boundless_runtime::InstructionContext;
    use boundless_sdk::{
        executable::*,
        gcode::{Arguments, Instruction, InstructionDefinition, InstructionError},
    };
    struct Hold(InstructionDefinition);
    struct Wait;
    impl Instruction<InstructionContext> for Hold {
        fn definition(&self) -> &InstructionDefinition {
            &self.0
        }
        fn executable(&self) -> bool {
            true
        }
        fn execute(
            &self,
            _: &Arguments,
            ctx: &mut InstructionContext,
        ) -> Result<(), InstructionError> {
            ctx.defer(Wait)
        }
    }
    impl ExecutableInstruction for Wait {
        fn planning(&self) -> PlanningPolicy {
            PlanningPolicy::Continue
        }
        async fn execute(
            self,
            ctx: ExecutionContext,
        ) -> Result<InstructionCompletion, ExecutionError> {
            ctx.sleep(Duration::from_secs(60)).await?;
            ctx.complete()
        }
    }
    let runtime = Runtime::new(&["Y".into(), "X".into()], |axes| {
        boundless_standard::dialects::standard(axes)?
            .into_builder()
            .instruction(Hold(InstructionDefinition::builder("M42").build()?))
            .build()
    })
    .unwrap();
    let ops = std::iter::once(MotionOperation::Planned("G90\nM42\nG01 X20 F180".into()));
    let (mut run, mut sample, _reader) = prepare_with_runtime(ops, runtime, 1);
    run.apply(Action::Start(()), &sample);
    tick(&mut run, &mut sample);
    wait_for_message(&run);
    assert!(run.pipeline.ready.is_full());
    let Message::Ready(entry) = run.pipeline.ready.try_recv().unwrap() else {
        panic!("expected prepared successor")
    };
    let Source::Planned(clock) = &entry.source else {
        panic!("expected a path clock")
    };
    let buffer = &clock.1.as_ref().unwrap().points;
    let deadline = std::time::Instant::now() + Duration::from_secs(5);
    while !buffer.is_full() {
        assert!(std::time::Instant::now() < deadline);
        std::thread::yield_now();
    }
    assert!(buffer.len() > 1);
    assert_eq!(run.kind, OperationKind::Instruction);
    assert_eq!(run.status().0, Execution::Running);
    assert_eq!(sample.command[1].position, 0.);
    run.apply(Action::Stop, &sample);
}
