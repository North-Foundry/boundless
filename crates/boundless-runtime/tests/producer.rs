use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    time::Duration,
};

use boundless_runtime::{Diagnostic, Limits, Program, Runtime, RuntimeError, run, run_controlled};
use boundless_standard::dialects::standard;

/**
 * Poll the producer gate during modal-only preparation before emitting a command.
 */
#[test]
fn gate_can_cancel_between_modal_only_preparation_rounds() {
    let source = format!("{}G04 P1\n", "G90\n".repeat(256));
    let program = Arc::new(compile_standard(&["X".into()], &source).unwrap());
    let mut gate_checks = 0;
    run_controlled(
        program,
        &[0.0],
        limits(),
        || {
            gate_checks += 1;
            gate_checks == 1
        },
        |_| panic!("cancelled preparation emitted motion"),
    )
    .unwrap();
    assert_eq!(gate_checks, 2);
}

/**
 * Provide a reusable program longer than a planner window.
 */
fn program() -> Arc<Program> {
    Arc::new(
        compile_standard(
            &["X".into()],
            &format!("G91\nG01 F600\n{}", "X1\n".repeat(65)),
        )
        .unwrap(),
    )
}

/**
 * Use ordinary linear-axis limits and a coarse deterministic cycle.
 */
fn limits() -> Limits {
    Limits {
        velocity: 50.0,
        acceleration: 200.0,
        jerk: 4000.0,
        cycle: Duration::from_millis(10),
    }
}

/**
 * Invalid inputs fail before the first callback, including non-finite values.
 */
#[test]
fn invalid_limits_and_initial_positions_emit_nothing() {
    let program = program();
    for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for field in 0..3 {
            let mut limits = limits();
            match field {
                0 => limits.velocity = invalid,
                1 => limits.acceleration = invalid,
                _ => limits.jerk = invalid,
            }
            assert!(matches!(
                run(Arc::clone(&program), &[0.0], limits, |_| panic!("emitted")),
                Err(RuntimeError::InvalidLimits)
            ));
        }
    }
    let mut zero_cycle = limits();
    zero_cycle.cycle = Duration::ZERO;
    assert!(matches!(
        run(Arc::clone(&program), &[0.0], zero_cycle, |_| panic!(
            "emitted"
        )),
        Err(RuntimeError::InvalidLimits)
    ));
    for initial in [vec![], vec![0.0, 0.0], vec![f64::NAN], vec![f64::INFINITY]] {
        assert!(matches!(
            run(Arc::clone(&program), &initial, limits(), |_| panic!(
                "emitted"
            )),
            Err(RuntimeError::InvalidInitialPosition)
        ));
    }
}

/**
 * Cancellation succeeds immediately, never emits again, and leaves reuse intact.
 */
#[test]
fn cancellation_discards_pending_work_without_fabricating_endpoint() {
    let program = program();
    for cancel_at in [1, 2, 100] {
        let mut count = 0;
        let mut last = 0.0;
        run(Arc::clone(&program), &[0.0], limits(), |position| {
            count += 1;
            last = position[0];
            count < cancel_at
        })
        .unwrap();
        assert_eq!(count, cancel_at);
        assert!(last < 65.0);
    }
    let mut last = 0.0;
    run(program, &[0.0], limits(), |position| {
        last = position[0];
        true
    })
    .unwrap();
    assert_eq!(last, 65.0);
}

/**
 * A gated callback models consumer backpressure or a frozen consumer: the
 * producer cannot progress while blocked, and releasing it preserves samples.
 * This verifies transport integration, not the consumer's braking algorithm.
 */
#[test]
fn bounded_transport_and_consumer_gate_preserve_exact_sequence() {
    let program = program();
    let mut expected = Vec::new();
    run(Arc::clone(&program), &[0.0], limits(), |position| {
        expected.push(position.to_vec());
        true
    })
    .unwrap();
    let (commands, receive_commands) = mpsc::sync_channel(1);
    let (release, receive_release) = mpsc::sync_channel::<()>(0);
    let complete = Arc::new(AtomicBool::new(false));
    let worker_complete = Arc::clone(&complete);
    let worker = std::thread::spawn(move || {
        let result = run(program, &[0.0], limits(), |position| {
            commands.send(position.to_vec()).is_ok() && receive_release.recv().is_ok()
        });
        worker_complete.store(true, Ordering::SeqCst);
        result
    });
    for position in &expected {
        assert_eq!(&receive_commands.recv().unwrap(), position);
        assert!(!complete.load(Ordering::SeqCst));
        release.send(()).unwrap();
    }
    worker.join().unwrap().unwrap();
    assert!(complete.load(Ordering::SeqCst));
    assert!(receive_commands.recv().is_err());
    assert_eq!(expected.last().unwrap(), &[65.0]);
}

/**
 * Disconnecting a bounded consumer cancels a producer on its dedicated thread.
 */
#[test]
fn disconnected_consumer_cancels_cleanly() {
    let (commands, receive_commands) = mpsc::sync_channel(0);
    let worker = std::thread::spawn(move || {
        run(program(), &[0.0], limits(), |position| {
            commands.send(position.to_vec()).is_ok()
        })
    });
    assert!(receive_commands.recv().unwrap()[0] < 65.0);
    drop(receive_commands);
    worker.join().unwrap().unwrap();
}

/**
 * Queued delivery completion is distinct from consuming the final command.
 */
#[test]
fn producer_completion_requires_consumer_drain_for_physical_completion() {
    let (commands, receive_commands) = mpsc::sync_channel(1);
    let mut limits = limits();
    limits.cycle = Duration::from_secs(60);
    let worker = std::thread::spawn(move || {
        run(program(), &[0.0], limits, |position| {
            commands.send(position.to_vec()).is_ok()
        })
    });
    worker.join().unwrap().unwrap();
    // The producer has returned, but the consumer has not applied this command.
    assert_eq!(receive_commands.recv().unwrap(), &[65.0]);
    assert!(receive_commands.recv().is_err());
}

/**
 * Compile using an explicitly configured standard dialect.
 */
fn compile_standard(axes: &[String], source: &str) -> Result<Program, Diagnostic> {
    Runtime::new(axes, standard)
        .expect("valid test axes")
        .compile(source)
}

/**
 * A chunk boundary preserves the full cycle trace, including nonzero
 * junction speed, across more moves than fit in the lookahead window.
 */
#[test]
fn chunked_trace_matches_linked_program_and_starts_before_exhaustion() {
    let runtime = Runtime::new(&["X".into()], standard).unwrap();
    let source = format!("G91\nG01 F600\n{}", "X1\n".repeat(65));
    let mut expected = Vec::new();
    run(
        Arc::new(runtime.compile(&source).unwrap()),
        &[0.0],
        limits(),
        |point| {
            expected.push(point[0]);
            true
        },
    )
    .unwrap();
    let consumed = std::cell::Cell::new(0);
    let sources = source.lines().map(|line| {
        consumed.set(consumed.get() + 1);
        line.to_owned()
    });
    let mut actual = Vec::new();
    boundless_runtime::PlanningSession::new()
        .run(
            &runtime,
            sources,
            &[0.0],
            limits(),
            || true,
            |point| {
                if actual.is_empty() {
                    assert!(consumed.get() < 67);
                }
                actual.push(point[0]);
                true
            },
        )
        .unwrap();
    assert_eq!(actual, expected);
}

/**
 * Reactive settlement changes the origin while G91, implicit G01 and feed
 * survive the preceding planner drain.
 */
#[test]
fn settled_run_resumes_from_updated_initial() {
    let runtime = Runtime::new(&["X".into()], standard).unwrap();
    let mut session = boundless_runtime::PlanningSession::default();
    for (initial, source, expected) in [(0.0, "G91\nG01 F600 X2", 2.0), (10.0, "X3", 13.0)] {
        let mut last = None;
        session
            .run(
                &runtime,
                std::iter::once(source.to_owned()),
                &[initial],
                limits(),
                || true,
                |point| {
                    last = Some(point[0]);
                    true
                },
            )
            .unwrap();
        assert_eq!(last, Some(expected));
    }
}
