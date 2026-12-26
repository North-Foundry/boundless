//! Finite mixed operations driven against an immediate feedback mirror.

use crate::{
    Axis, AxisOwnership, DriveState, Execution, Limits,
    cycle::{
        Action, MotionExecution, Sample, operations::Operations, path_clock::Clock,
        reactive::observation,
    },
    producer::Producer,
};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, MotionOperation, OperationKind,
    TraversalConfig, TraversalItem, TraversalPath, TraversalSequence,
};
use std::time::Duration;

const LIMITS: Limits = Limits {
    velocity: 1.,
    acceleration: 100.,
    jerk: 10_000.,
    cycle: Duration::from_millis(1),
};
const HORIZON: usize = 10_000;

/**
 * Run one complete sequence and a matching standalone planned clock.
 * Slots are planned, reactive, traversal, handoff and standalone planned.
 */
pub fn trial(
    runtime: std::sync::Arc<boundless_runtime::Runtime>,
    mut exchange: impl FnMut(usize, &mut dyn FnMut()),
) {
    let axes = ["X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let bounds = AxisKinematicLimits::new(
        space.clone(),
        [AxisKinematicLimit::new(Some(1.), Some(100.), Some(100.), Some(10_000.)).unwrap(); 2],
    )
    .unwrap();
    let line = |a, b| {
        LinearPath::new(
            space.position([a, 0.]).unwrap(),
            space.position([b, 0.]).unwrap(),
        )
        .unwrap()
    };
    let operations = vec![
        MotionOperation::Planned("G90 G01 X0.2 F60".into()),
        MotionOperation::Reactive {
            path: TraversalPath::Line(line(0.2, 0.4)),
            limits: bounds.clone(),
            channel: 0,
            max_advance_velocity: 1.,
            max_retract_velocity: 0.75,
        },
        MotionOperation::Traversal {
            sequence: TraversalSequence {
                items: vec![TraversalItem {
                    path: TraversalPath::Line(line(0.4, 0.5)),
                    config: TraversalConfig {
                        channel: 0,
                        max_duration: Duration::from_millis(500),
                        max_advance_velocity: 1.,
                        max_retract_velocity: 0.75,
                        return_velocity: 1.,
                        periodic: None,
                    },
                }],
            },
            limits: bounds,
        },
        MotionOperation::Planned("G90 G01 X0.6 F60".into()),
    ];
    let mut sample = Sample {
        inputs: crate::external_control_workload::image(),
        ..Default::default()
    };
    for feedback in &mut sample.feedback[..2] {
        feedback.state = DriveState::Enabled;
    }
    // The virtual worker runs faster than wall time. Both short paths fit
    // their point buffers and all four entries fit the admission queue.
    // Wait for the planner to release the iterator after its final run so
    // the second boundary exchange measures activation, never starvation.
    let (lifetime, released) = crossbeam_channel::bounded::<()>(0);
    let operations = operations.into_iter().inspect(move |_| {
        let _keep_alive = &lifetime;
    });
    let (publisher, _reader) = observation::mixed(1);
    let mut source = Operations::prepare(
        boundless_sdk::OperationStream::new(operations, 1),
        Box::new(|owned| owned.indices().eq([0, 1])),
        &axes,
        LIMITS,
        &sample,
        publisher,
        Some(runtime.clone()),
        4,
        None,
    )
    .unwrap();
    assert_eq!(
        released.recv_timeout(Duration::from_secs(5)),
        Err(crossbeam_channel::RecvTimeoutError::Disconnected)
    );
    source.apply(Action::Start(()), &sample);
    let mut measured = [false; 5];
    let mut boundary_prepares = 0;
    let mut completed = false;
    let mut planned_tick = 0;
    let mut planned_position = 0.;
    for tick in 1..=HORIZON {
        crate::external_control_workload::signal(&mut sample.inputs, tick as u64, 1.);
        let status = source.operation_status();
        let boundary = status.state == Execution::Completed && status.overall == Execution::Running;
        let slot = if boundary {
            boundary_prepares += 1;
            3
        } else {
            boundary_prepares = 0;
            match status.kind {
                OperationKind::Instruction => unreachable!(),
                OperationKind::Planned => 0,
                OperationKind::Reactive => 1,
                OperationKind::Traversal => 2,
            }
        };
        let cruise = (sample.command[0].velocity - 1.).abs() < 1e-8;
        let probe = if boundary {
            boundary_prepares == 2 && !measured[3]
        } else {
            slot < 3 && cruise && !measured[slot]
        };
        let mut step = || advance(&mut source, &mut sample);
        if probe {
            exchange(slot, &mut step);
            measured[slot] = true;
        } else {
            step();
        }
        if probe {
            if slot == 3 {
                assert_ne!(source.operation_status().index, status.index);
            } else {
                assert!((sample.command[0].velocity - 1.).abs() < 1e-8);
                if slot == 0 {
                    planned_tick = tick;
                    planned_position = sample.command[0].position;
                }
            }
        }
        let (state, fault) = source.status();
        assert_ne!(state, Execution::Faulted, "{fault:?}");
        if state == Execution::Completed {
            assert!(measured[..4].iter().all(|v| *v), "{measured:?}");
            assert!((sample.command[0].position - 0.6).abs() < 1e-8);
            completed = true;
            break;
        }
    }
    assert!(completed);
    assert!(planned_tick > 0 && measured[..4].iter().all(|v| *v));

    drop(source);
    let mut origin = Sample {
        inputs: crate::external_control_workload::image(),
        ..Default::default()
    };
    for feedback in &mut origin.feedback[..2] {
        feedback.state = DriveState::Enabled;
    }
    let program = crate::Prepared::compile(runtime, "G90 G01 X0.2 F60".into()).unwrap();
    let (producer, stream) = Producer::start(
        &program,
        vec![0.; 2],
        LIMITS,
        AxisOwnership::all(2).unwrap(),
    )
    .unwrap();
    // Match the mixed clock's prefilled first tick without consuming EOF.
    {
        let mut ready = crossbeam_channel::Select::new();
        ready.recv(&stream.terminal);
        ready.ready_timeout(Duration::from_secs(5)).unwrap();
    }
    producer.cancel_and_join().unwrap();
    let mut clock = Clock::new(AxisOwnership::all(2).unwrap());
    clock.start_prepared(stream, &origin);
    for tick in 1..=planned_tick {
        crate::external_control_workload::signal(&mut origin.inputs, tick as u64, 1.);
        if tick == planned_tick {
            assert!((origin.command[0].velocity - 1.).abs() < 1e-8);
            exchange(4, &mut || advance(&mut clock, &mut origin));
            measured[4] = true;
            assert!((origin.command[0].velocity - 1.).abs() < 1e-8);
            assert!((origin.command[0].position - planned_position).abs() < 1e-8);
        } else {
            advance(&mut clock, &mut origin);
        }
    }
    assert!(measured[4]);
}

/**
 * Advance one exchange with immediate virtual drive feedback.
 */
fn advance(source: &mut impl MotionExecution, sample: &mut Sample) {
    source.prepare(sample, 2, LIMITS.cycle);
    for i in 0..2 {
        sample.feedback[i].position = sample.command[i].position;
        sample.feedback[i].velocity = sample.command[i].velocity;
    }
    source.settle(sample, 2, LIMITS.cycle.as_secs_f64());
}
