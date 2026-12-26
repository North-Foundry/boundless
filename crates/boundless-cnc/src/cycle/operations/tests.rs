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
    let (publisher, reader) = observation::mixed(&operations).unwrap();
    let limits = Limits {
        velocity: 4.,
        acceleration: 100.,
        jerk: 10000.,
        cycle: PERIOD,
    };
    let runtime = Runtime::new(
        &["Y".into(), "X".into()],
        boundless_standard::dialects::standard,
    )
    .unwrap();
    let mut run = Operations::prepare(
        operations,
        |_| true,
        &axes,
        limits,
        &sample,
        publisher,
        Some(&runtime),
    )
    .unwrap();
    run.apply(Action::Start(()), &sample);
    (run, sample, reader)
}

/**
 * Prepare repeated returns with distinct generation sizes at the same origin.
 */
fn traversal(count: usize) -> MotionOperation {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let path = TraversalPath::Line(
        LinearPath::new(
            space.position([0.]).unwrap(),
            space.position([0.01]).unwrap(),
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
            assert_eq!(run.entries[1].source.status().0, Execution::Empty);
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
        MotionOperation::Planned("G90 G01 X1 F60".into()),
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
    assert_eq!(run.entries[1].source.status().0, Execution::Empty);
}

/**
 * Reject all intermediate reports for many consecutive traversals. Reusing
 * slots must preserve the latest generation without leaking old item flags.
 */
#[test]
fn stress_rejected_reports_across_traversal_generations() {
    let (mut run, mut sample, reader) = fixture((0..256).map(|i| traversal(1 + i % 3)).collect());
    assert!(run.ownership.indices().eq([1]));
    for _ in 0..250_000 {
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
