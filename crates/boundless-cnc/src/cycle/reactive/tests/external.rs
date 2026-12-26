//! External demand units, exchange latency and deterministic response measurements.

use super::{INITIAL, LogicalTicks, Reactive, limits, run_with_inputs};
use crate::{
    Error,
    cycle::Action,
    cycle::reactive::tests::signal,
    external_control_workload::{Scale, noise, phases, response::cases},
};

/**
 * Check both full scales, interior values and the adjacent invalid floats.
 */
#[test]
fn directional_scales_reject_invalid_configuration_and_demand() {
    for bad in [-1., f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(Scale::new(bad, 1.), Err(Error::Configuration)));
        assert!(matches!(Scale::new(1., bad), Err(Error::Configuration)));
    }
    let scale = Scale::new(3., 1.).unwrap();
    for (demand, target) in [(-1., -1.), (-0.5, -0.5), (0., 0.), (0.5, 1.5), (1., 3.)] {
        assert_eq!(scale.velocity(demand), Ok(target));
    }
    assert_eq!(Scale::new(0., 2.).unwrap().velocity(1.), Ok(0.));
    assert_eq!(Scale::new(2., 0.).unwrap().velocity(-1.), Ok(0.));
    for demand in [
        1f64.next_up(),
        (-1f64).next_down(),
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
    ] {
        assert_eq!(scale.velocity(demand), Err("INVALID_INPUT"));
    }
}

/**
 * Exercise amplitude steps, a stop, periodic and adjacent sign changes
 * and deterministic noise from a simulated external device.
 */
fn demand(n: u64) -> f64 {
    match n {
        1..=700 => 1.,
        701..=1100 => 0.5,
        1101..=1700 => -1.,
        1701..=2300 => 0.,
        2301..=3700 => {
            if (n / 350).is_multiple_of(2) {
                1.
            } else {
                -1.
            }
        }
        3701..=3800 => {
            if n.is_multiple_of(2) {
                1.
            } else {
                -1.
            }
        }
        _ => noise(n),
    }
}

/**
 * Independently integrate the expected physical target. Only a single
 * activation may be needed for the entire changing input sequence.
 */
#[test]
fn normalized_demand_reaches_next_exchange_without_queueing() {
    let scale = Scale::new(2., 1.).unwrap();
    let result = run_with_inputs(
        limits(),
        5000,
        |sample| {
            Reactive::new(1, 3, limits(), sample)
                .unwrap()
                .with_control(0, move |value, _| scale.velocity(value))
                .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        |n| signal(n, demand(n)),
    );
    assert_eq!(result.outcome, Ok(()));
    let mut reference = limits().online_motion(INITIAL[1]).unwrap();
    for (n, batch) in result.commands[..5000].iter().enumerate().skip(1) {
        let value = demand(n as u64);
        let target = if value > 0. { 2. * value } else { value };
        let state = reference.tick(target, limits().cycle).unwrap();
        let point = batch[1];
        assert_eq!(
            (point.position, point.velocity),
            (state.position, state.velocity)
        );
    }
    assert_eq!(result.commands[1100][1].velocity, 1.);
    assert!(result.commands[1101][1].velocity < 1.);
    assert_eq!(result.commands[1700][1].velocity, -1.);
    assert_eq!(result.commands[2300][1].velocity, 0.);
}

/**
 * Verify the benchmark captures the specified branch of the motion,
 * distinguishing admission from the first different outgoing reference.
 */
#[test]
fn reversal_metrics_follow_real_exchanges() {
    let [flip, braking, opposite] = phases();
    assert!(flip < braking && braking < opposite);
    for case in cases() {
        let response = case.measure(LogicalTicks(10000));

        assert_eq!(response.acquired, response.applied);
        assert!(
            response.zero_lower <= response.zero_upper && response.zero_upper <= response.opposite
        );
        assert!(response.residual >= 0. && response.travel >= response.residual - 1e-12);
        assert!(response.initial.velocity * response.target <= 0.);
        let state = response.initial;
        if case.name == "rising" {
            assert!(response.reached.is_none());
            assert!(state.acceleration > 0.);
        } else {
            assert!(response.reached.is_some_and(|n| n >= response.opposite));
        }
        match case.name {
            "cruise" | "fast" | "slow" => {
                assert_eq!((state.velocity, state.acceleration), (case.advance, 0.))
            }
            "rest" | "join" => assert_eq!(
                (
                    state.velocity,
                    state.acceleration,
                    response.residual,
                    response.opposite
                ),
                (0., 0., 0., 1)
            ),
            "return" => assert_eq!(state.velocity, -case.retract),
            "quick" => assert!(
                state.velocity < 0. && state.velocity > -case.retract && state.acceleration < 0.
            ),
            "accelerating" => assert!(
                state.acceleration > 0.
                    && state.velocity > 0.8 * case.advance
                    && state.velocity < case.advance
            ),
            "decelerating" => assert!(state.acceleration < 0. && state.velocity > 0.),
            "endpoint" => {
                assert!(state.position > 1.8 && state.position + response.residual <= 2.005)
            }
            "arc" => assert!(
                state.position > 2.
                    && state.position + response.residual < 2. + std::f64::consts::FRAC_PI_2
            ),
            _ => {}
        }
        if !matches!(case.name, "accelerating" | "decelerating" | "endpoint") {
            assert_eq!(response.first_difference, response.acquired);
        }
    }
}
