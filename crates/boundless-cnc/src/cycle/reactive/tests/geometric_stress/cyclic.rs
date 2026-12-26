//! Exercise feedback-driven mixed paths and coordinated braking faults.

use super::super::run_with_inputs;
use super::{TICKS, limits, path, plane, verify_run};
use crate::{
    Composite, Execution, ShutdownError,
    cycle::reactive::tests::Stimulus,
    cycle::{Action, MotionExecution, Sample, reactive::Reactive},
};

type PairStart = (Option<()>, Option<f64>);

/**
 * Map the current process channel to a velocity. Reserved values exercise
 * controller failures without changing the geometric workload.
 */
fn controller(value: f64, _: crate::CycleContext<'_>) -> Result<f64, &'static str> {
    match value {
        98. => Ok(f64::NAN),
        99. => Err("CONTROLLER_FAILURE"),
        _ => Ok(value),
    }
}

/**
 * Compose a cyclic path controller with an independently commanded axis.
 */
fn controlled_pair(sample: &Sample, run: usize) -> impl MotionExecution<Start = PairStart> + use<> {
    let (slots, peer_slot) = plane(run);
    let path = path(sample, run).with_control(0, controller).unwrap();
    let peer = Reactive::new(peer_slot, 3, limits(), sample).unwrap();
    Composite::new(path, peer, &sample.command[..3], |a, b| {
        a.owns(slots[0]) && a.owns(slots[1]) && b.indices().eq([peer_slot])
    })
    .unwrap()
}

/**
 * Generate a fresh process image each exchange, including reversals and zero
 * requests after the endpoint checks.
 */
fn cyclic_inputs(exchange: u64) -> Stimulus {
    let magnitude = 1.7 + ((exchange * 37) % 30) as f64 / 100.;
    let value = match exchange {
        0..6_500 => magnitude,
        6_500..13_000 => -magnitude,
        _ if exchange.is_multiple_of(211) => 0.,
        _ if (exchange / 173).is_multiple_of(2) => magnitude,
        _ => -magnitude,
    };
    let mut inputs = Stimulus::new(exchange);
    inputs.numeric[0] = Some(value);
    inputs
}

/**
 * Schedule lifecycle changes and updates for the independent axis only.
 */
fn cyclic_actions(tick: usize) -> Option<Action<PairStart>> {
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
 * Check the same geometry, dynamics and ownership as the external workload.
 * The shared worker fixture also checks the cyclic heap counters.
 */
fn exercise_cyclic(runs: usize) -> usize {
    let mut exchanges = 0;
    for run in 0..runs {
        let result = run_with_inputs(
            limits(),
            TICKS,
            move |sample| controlled_pair(sample, run),
            |tick, _, _| Ok(cyclic_actions(tick)),
            cyclic_inputs,
        );
        verify_run(&result, run);
        exchanges += result.commands.len();
    }
    exchanges
}

/**
 * Exercise cyclic control in the ordinary test suite.
 */
#[test]
fn cyclic_mixed_worker_smoke() {
    assert!(exercise_cyclic(1) >= TICKS);
}

/**
 * Run at least one million exchanges through the cyclic controller.
 */
#[test]
#[ignore = "release stress"]
fn million_cyclic_geometric_worker_exchanges() {
    assert!(exercise_cyclic(64) >= 1_000_000);
    cyclic_faults();
}

/**
 * Produce missing, stale, invalid and rejected inputs while both children move.
 */
fn fault_inputs(exchange: u64, case: usize) -> Stimulus {
    let mut inputs = cyclic_inputs(exchange);
    if exchange == 150 {
        match case {
            0 => inputs.numeric[0] = None,
            1 => inputs.exchange -= 1,
            2 => inputs.numeric[0] = Some(f64::NAN),
            3 => inputs.numeric[0] = Some(f64::INFINITY),
            4 => inputs.numeric[0] = Some(98.),
            5 => inputs.numeric[0] = Some(99.),
            _ => unreachable!(),
        }
    }
    inputs
}

/**
 * Verify that a bad input or controller result brakes both children and
 * latches the expected fault until the composed motion has settled.
 */
#[test]
fn cyclic_faults() {
    let inputs: [fn(u64) -> Stimulus; 6] = [
        |n| fault_inputs(n, 0),
        |n| fault_inputs(n, 1),
        |n| fault_inputs(n, 2),
        |n| fault_inputs(n, 3),
        |n| fault_inputs(n, 4),
        |n| fault_inputs(n, 5),
    ];
    for (input, code) in inputs.into_iter().zip([
        "INVALID_INPUT",
        "INVALID_INPUT",
        "INVALID_INPUT",
        "INVALID_INPUT",
        "INVALID_REQUEST",
        "CONTROLLER_FAILURE",
    ]) {
        let result = run_with_inputs(
            limits(),
            1_200,
            |sample| controlled_pair(sample, 0),
            |tick, _, _| Ok((tick == 1).then_some(Action::Start((Some(()), Some(0.7))))),
            input,
        );
        assert_eq!(result.outcome, Err(ShutdownError::Motion(code)));
        let braking = result
            .reports
            .iter()
            .find(|report| report.state == Execution::Stopping)
            .expect("missing controlled braking");
        assert!(braking.sample.command[2].velocity.abs() > 0.);
        assert!(braking.sample.command[1].velocity.abs() > 0.);
        let terminal = result.reports.last().unwrap();
        assert_eq!(terminal.state, Execution::Faulted);
        assert_eq!(terminal.fault, Some(code));
        assert!(terminal.sample.settled(3));
        assert!(terminal.sample.cycles > braking.sample.cycles);
    }
}
