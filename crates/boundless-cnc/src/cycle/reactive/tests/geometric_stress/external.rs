//! Exercise normalized external requests through the real cyclic worker.

use super::super::{run_execution, run_with_inputs};
use super::{TICKS, limits, path, plane, verify_run};
use crate::{
    Composite, Execution, Setpoint, ShutdownError,
    cycle::reactive::tests::Stimulus,
    cycle::reactive::tests::signal,
    cycle::{Action, MotionExecution, Sample, reactive::Reactive},
    external_control_workload::{Scale, noise},
};

type PairStart = (Option<()>, Option<f64>);

/**
 * Prepare the path with normalized control and reserve an independent peer.
 */
fn external_pair(sample: &Sample, run: usize) -> impl MotionExecution<Start = PairStart> + use<> {
    let (slots, peer_slot) = plane(run);
    let scale = Scale::new(2., 1.8).unwrap();
    let path = path(sample, run)
        .with_control(0, move |value, _| scale.velocity(value))
        .unwrap();
    let peer = Reactive::new(peer_slot, 3, limits(), sample).unwrap();
    Composite::new(path, peer, &sample.command[..3], |a, b| {
        a.owns(slots[0]) && a.owns(slots[1]) && b.indices().eq([peer_slot])
    })
    .unwrap()
}

/**
 * Send a fresh normalized demand every exchange, including both saturations,
 * zero, noisy amplitudes and repeated changes of direction.
 */
fn external_inputs(exchange: u64) -> Stimulus {
    let magnitude = 0.9 + 0.09 * noise(exchange).abs();
    let demand = match exchange {
        0..6_500 if exchange.is_multiple_of(31) => 1.,
        0..6_500 => magnitude,
        6_500..13_000 if exchange.is_multiple_of(31) => -1.,
        6_500..13_000 => -magnitude,
        _ if exchange.is_multiple_of(211) => 0.,
        _ if exchange.is_multiple_of(17) => {
            if (exchange / 173).is_multiple_of(2) {
                1.
            } else {
                -1.
            }
        }
        _ if (exchange / 173).is_multiple_of(2) => magnitude,
        _ => -magnitude,
    };
    signal(exchange, demand)
}

/**
 * Schedule only peer targets and lifecycle actions; the path reads the bus.
 */
fn actions(tick: usize) -> Option<Action<PairStart>> {
    match tick {
        1 => Some(Action::Start((Some(()), Some(0.7)))),
        150 | 2_200 | 7_400 => Some(Action::Pause),
        950 | 3_000 | 8_200 => Some(Action::Resume),
        15_500 => Some(Action::Stop),
        151..950 | 2_201..3_000 | 7_401..8_200 | 15_501.. => None,
        _ => Some(Action::Start((
            None,
            Some(if tick.is_multiple_of(2) { 0.7 } else { -0.6 }),
        ))),
    }
}

/**
 * Run the peer alone with the same commands to establish its exact trace.
 */
fn peer_reference(run: usize) -> Vec<[Setpoint; 3]> {
    let (_, slot) = plane(run);
    let result = run_execution(
        limits(),
        TICKS,
        move |sample| Reactive::new(slot, 3, limits(), sample).unwrap(),
        |tick, _, _| {
            Ok(actions(tick).map(|action| match action {
                Action::Start((_, target)) => Action::Start(target.unwrap()),
                Action::Pause => Action::Pause,
                Action::Resume => Action::Resume,
                Action::Stop => Action::Stop,
            }))
        },
    );
    assert_eq!(result.outcome, Ok(()));
    result.commands
}

/**
 * Check every exchanged path reference and compare every peer reference with
 * the independent run. The shared bus checks heap activity across the cycle.
 */
fn exercise(runs: usize) -> usize {
    let mut exchanges = 0;
    for run in 0..runs {
        let reference = peer_reference(run);
        let result = run_with_inputs(
            limits(),
            TICKS,
            move |sample| external_pair(sample, run),
            |tick, _, _| Ok(actions(tick)),
            external_inputs,
        );
        verify_run(&result, run);
        let held = result.commands.last().unwrap();
        assert!(held.iter().all(|axis| axis.velocity == 0.));
        assert!(
            result.commands[result.commands.len() - 100..]
                .iter()
                .all(|batch| batch == held)
        );
        let (_, slot) = plane(run);
        assert_eq!(result.commands.len(), reference.len());
        for (tick, (actual, expected)) in result.commands.iter().zip(&reference).enumerate() {
            assert_eq!(actual[slot], expected[slot], "run {run} tick {tick}");
        }
        exchanges += result.commands.len();
    }
    exchanges
}

/**
 * Exercise normalized mixed motion and independent peer targets in CI.
 */
#[test]
fn external_mixed_worker_smoke() {
    assert!(exercise(1) >= TICKS);
}

/**
 * Run at least one million exchanges with repeated reversals and holds.
 */
#[test]
#[ignore = "release stress"]
fn million_external_geometric_worker_exchanges() {
    assert!(exercise(64) >= 1_000_000);
    external_faults();
}

/**
 * Inject a missing, stale, nonfinite or out of range request while both
 * sources are moving. A subsequent valid image cannot cancel the fault.
 */
fn faulty_inputs(exchange: u64, case: usize) -> Stimulus {
    let mut inputs = external_inputs(exchange);
    if exchange == 150 {
        match case {
            0 => inputs.numeric[0] = None,
            1 => inputs.exchange -= 1,
            2 => inputs.numeric[0] = Some(f64::NAN),
            3 => inputs.numeric[0] = Some(f64::INFINITY),
            4 => inputs.numeric[0] = Some(1.01),
            5 => inputs.numeric[0] = Some(-1.01),
            _ => unreachable!(),
        }
    }
    inputs
}

/**
 * Verify coordinated braking and the latched input fault for each failure.
 */
#[test]
fn external_faults() {
    for case in 0..6 {
        let result = run_with_inputs(
            limits(),
            1_200,
            |sample| external_pair(sample, 0),
            |tick, _, _| Ok((tick == 1).then_some(Action::Start((Some(()), Some(0.7))))),
            move |exchange| faulty_inputs(exchange, case),
        );
        assert_eq!(result.outcome, Err(ShutdownError::Motion("INVALID_INPUT")));
        let braking = result
            .reports
            .iter()
            .find(|report| report.state == Execution::Stopping)
            .expect("missing coordinated braking");
        let (slots, peer) = plane(0);
        assert!(
            slots
                .iter()
                .any(|&i| braking.sample.command[i].velocity != 0.)
        );
        assert!(braking.sample.command[peer].velocity != 0.);
        let terminal = result.reports.last().unwrap();
        assert_eq!(terminal.state, Execution::Faulted);
        assert_eq!(terminal.fault, Some("INVALID_INPUT"));
        assert!(terminal.sample.settled(3));
        assert!(terminal.sample.cycles > braking.sample.cycles);
    }
}

/**
 * Loss during a hold is ignored until resume; loss after Stop cannot restart
 * either child or replace the controlled stop with an input fault.
 */
#[test]
fn external_input_obeys_lifecycle() {
    for stop in [false, true] {
        let result = run_with_inputs(
            limits(),
            1_500,
            |sample| external_pair(sample, 0),
            move |tick, _, _| {
                Ok(match tick {
                    1 => Some(Action::Start((Some(()), Some(0.7)))),
                    150 if stop => Some(Action::Stop),
                    150 => Some(Action::Pause),
                    950 if !stop => Some(Action::Resume),
                    _ => None,
                })
            },
            |exchange| {
                if exchange < 150 {
                    external_inputs(exchange)
                } else {
                    Stimulus::new(exchange)
                }
            },
        );
        let terminal = result.reports.last().unwrap();
        assert!(terminal.sample.settled(3));
        if stop {
            assert_eq!(result.outcome, Ok(()));
            assert_eq!(terminal.state, Execution::Stopped);
            let held = result.commands.last().unwrap();
            assert!(result.commands[1_000..].iter().all(|batch| batch == held));
        } else {
            assert!(result.reports.iter().any(|r| r.state == Execution::Paused));
            assert_eq!(result.outcome, Err(ShutdownError::Motion("INVALID_INPUT")));
            assert_eq!(terminal.state, Execution::Faulted);
            assert_eq!(result.commands[949], result.commands[950]);
        }
    }
}
