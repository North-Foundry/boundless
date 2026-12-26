//! Exercise partial periodic retraction through the simulated cyclic worker.

use super::{
    cyclic_geometry::{Geometry, source},
    geometric::configuration,
    geometric_mapping::stationary,
    run_with_inputs,
};
use crate::{
    ShutdownError,
    cycle::reactive::tests::signal,
    cycle::{
        Action,
        reactive::traversal::{
            InfeasibleRetractionPolicy, PeriodicRetractionConfig, RetractionDestination,
            TimedTraversalConfig, TraversalStatus,
        },
    },
};
use std::time::Duration;

const TRIGGER: usize = 520;
const REVERSE: usize = 400;
const CYCLES: usize = 4000;

/**
 * Configure a long dwell so the worker retains the reached reference for
 * inspection. The timeout leaves the periodic return in control.
 */
fn settings(
    interval: usize,
    destination: RetractionDestination,
    infeasible: InfeasibleRetractionPolicy,
) -> TimedTraversalConfig {
    let period = configuration().cycle;
    TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_secs(30),
        max_advance_velocity: 3.,
        max_retract_velocity: 1.5,
        return_velocity: 2.5,
        periodic: Some(PeriodicRetractionConfig {
            interval: period * interval as u32,
            dwell: Duration::from_secs(60),
            return_velocity: 2.,
            destination,
            infeasible,
        }),
    }
}

/**
 * Convert scalar travel to machine XY independently of the tracker.
 * The fixtures start at (-20, 11); Z occupies the independent slot.
 */
fn point(shape: Geometry, distance: f64) -> [f64; 2] {
    match shape {
        Geometry::Line => {
            let length = 4f64.hypot(6.);
            [-20. - 4. * distance / length, 11. + 6. * distance / length]
        }
        Geometry::Polyline => {
            if distance <= 3. {
                [-20., 11. + distance]
            } else if distance <= 7. {
                [-20. - (distance - 3.), 14.]
            } else {
                [-24., 14. + distance - 7.]
            }
        }
        Geometry::Arc | Geometry::Circle => {
            let angle = distance / 3.;
            [-23. + 3. * angle.cos(), 11. + 3. * angle.sin()]
        }
        Geometry::Mixed => {
            if distance <= 3. {
                [-20., 11. + distance]
            } else if distance <= 3. + std::f64::consts::PI {
                let angle = (distance - 3.) / 2.;
                [-22. + 2. * angle.cos(), 14. + 2. * angle.sin()]
            } else {
                [-22. - (distance - 3. - std::f64::consts::PI), 16.]
            }
        }
    }
}

/**
 * Read the scalar position from a point on the initial element or arc.
 * This is used only for the chosen trigger positions, before any reversal.
 */
fn scalar(shape: Geometry, x: f64, y: f64) -> f64 {
    match shape {
        Geometry::Line => ((x + 20.) * -4. + (y - 11.) * 6.) / 4f64.hypot(6.),
        Geometry::Polyline => {
            if y < 14. {
                y - 11.
            } else if x > -24. {
                3. + (-20. - x)
            } else {
                7. + (y - 14.)
            }
        }
        Geometry::Arc | Geometry::Circle => {
            3. * (y - 11.).atan2(x + 23.).rem_euclid(std::f64::consts::TAU)
        }
        Geometry::Mixed => {
            if y < 14. {
                y - 11.
            } else if x >= -22. {
                3. + 2. * (y - 14.).atan2(x + 22.)
            } else {
                3. + std::f64::consts::PI + (-22. - x)
            }
        }
    }
}

/**
 * Measure distance to a finite line segment.
 */
fn segment_distance(point: [f64; 2], start: [f64; 2], end: [f64; 2]) -> f64 {
    let delta = [end[0] - start[0], end[1] - start[1]];
    let fraction = (((point[0] - start[0]) * delta[0] + (point[1] - start[1]) * delta[1])
        / (delta[0] * delta[0] + delta[1] * delta[1]))
        .clamp(0., 1.);
    (point[0] - (start[0] + fraction * delta[0])).hypot(point[1] - (start[1] + fraction * delta[1]))
}

/**
 * Measure distance to the finite arc used by the fixtures.
 */
fn arc_distance(point: [f64; 2], center: [f64; 2], radius: f64, sweep: f64) -> f64 {
    let angle = (point[1] - center[1])
        .atan2(point[0] - center[0])
        .clamp(0., sweep);
    (point[0] - (center[0] + radius * angle.cos()))
        .hypot(point[1] - (center[1] + radius * angle.sin()))
}

/**
 * Check every exchanged position against the original geometric elements.
 */
fn geometry_error(shape: Geometry, point: [f64; 2]) -> f64 {
    let segment = |a, b| segment_distance(point, a, b);
    match shape {
        Geometry::Line => segment([-20., 11.], [-24., 17.]),
        Geometry::Polyline => segment([-20., 11.], [-20., 14.])
            .min(segment([-20., 14.], [-24., 14.]))
            .min(segment([-24., 14.], [-24., 17.])),
        Geometry::Circle => ((point[0] + 23.).hypot(point[1] - 11.) - 3.).abs(),
        Geometry::Arc => arc_distance(point, [-23., 11.], 3., std::f64::consts::PI),
        Geometry::Mixed => segment([-20., 11.], [-20., 14.])
            .min(arc_distance(
                point,
                [-22., 14.],
                2.,
                std::f64::consts::FRAC_PI_2,
            ))
            .min(segment([-22., 16.], [-25., 16.])),
    }
}

/**
 * Obtain the trigger position from an independent worker with no periodic
 * policy. The action at exchange N takes effect at exchange N + 1.
 */
fn trigger_position(shape: Geometry, interval: usize, reverse: bool) -> f64 {
    let scale = crate::cycle::reactive::control::Scale::new(3., 1.5).unwrap();
    let run = run_with_inputs(
        configuration(),
        interval + 10,
        |sample| {
            source(sample, shape)
                .with_control(0, move |v, _| scale.velocity(v))
                .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        move |tick| {
            signal(
                tick,
                if reverse && tick > REVERSE as u64 {
                    -1.
                } else {
                    1.
                },
            )
        },
    );
    assert_eq!(run.outcome, Ok(()));
    let command = run.commands[interval];
    if reverse {
        let direction = [-4., 6.];
        assert!(command[1].velocity * direction[0] + command[2].velocity * direction[1] < 0.);
    } else {
        assert!(command[1].velocity != 0. || command[2].velocity != 0.);
    }
    scalar(shape, command[1].position, command[2].position)
}

/**
 * Run one periodic traversal with a valid external signal throughout.
 */
fn run_partial(
    shape: Geometry,
    config: TimedTraversalConfig,
    reverse: bool,
    cycles: usize,
    status: &mut TraversalStatus,
) -> super::Run {
    run_with_inputs(
        configuration(),
        cycles,
        |sample| {
            source(sample, shape)
                .with_timed_traversal(config, status)
                .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        move |tick| {
            signal(
                tick,
                if reverse && tick > REVERSE as u64 {
                    -1.
                } else {
                    1.
                },
            )
        },
    )
}

/**
 * Check the final held reference and the owned axes' motion between exchanges.
 */
fn check_hold(run: &super::Run, shape: Geometry, destination: f64) {
    assert_eq!(run.outcome, Ok(()));
    let [x, y] = point(shape, destination);
    let held = run.commands.last().unwrap();
    assert!((held[1].position - x).abs() < 1e-8, "{shape:?}: {held:?}");
    assert!((held[2].position - y).abs() < 1e-8, "{shape:?}: {held:?}");
    assert_eq!(held[1].velocity, 0.);
    assert_eq!(held[2].velocity, 0.);
    assert!(run.commands[CYCLES - 100..].iter().all(|c| c == held));
    let max_step = 4.0 * 2f64.sqrt() * configuration().cycle.as_secs_f64();
    for pair in run.commands.windows(2) {
        assert_eq!(pair[0][0].position, 7.);
        assert_eq!(pair[0][0].velocity, 0.);
        let error = geometry_error(shape, [pair[1][1].position, pair[1][2].position]);
        assert!(error < 1e-8, "{shape:?}: geometry error {error}");
        let delta_velocity = 8.0 * configuration().cycle.as_secs_f64();
        for (old, new) in pair[0][1..].iter().zip(&pair[1][1..]) {
            assert!((new.velocity - old.velocity).abs() <= delta_velocity + 1e-8);
        }
        let dx = pair[1][1].position - pair[0][1].position;
        let dy = pair[1][2].position - pair[0][2].position;
        assert!(dx.hypot(dy) <= max_step + 1e-9);
        assert!(
            pair[1]
                .iter()
                .all(|c| c.position.is_finite() && c.velocity.is_finite())
        );
    }
}

/**
 * Partial returns follow each geometry, including the circular path.
 */
#[test]
fn partial_returns_follow_line_polyline_arc_and_mixed_geometry() {
    for shape in [
        Geometry::Line,
        Geometry::Polyline,
        Geometry::Arc,
        Geometry::Circle,
        Geometry::Mixed,
    ] {
        let trigger = trigger_position(shape, TRIGGER, false);
        let mut status = TraversalStatus::default();
        let config = settings(
            TRIGGER,
            RetractionDestination::Distance(1.),
            InfeasibleRetractionPolicy::Fault,
        );
        let run = run_partial(shape, config, false, CYCLES, &mut status);
        let result = status.retraction.unwrap();
        assert!((result.trigger - trigger).abs() < 1e-8, "{shape:?}");
        assert!((result.nominal - (trigger - 1.)).abs() < 1e-8);
        assert_eq!(result.effective, result.nominal);
        assert!(!result.fallback);
        assert!(!result.dwell_complete);
        check_hold(&run, shape, trigger - 1.);
    }
}

/**
 * Retrace across multiple elements and stop exactly at the first junction.
 */
#[test]
fn partial_return_crosses_elements_and_can_land_on_a_junction() {
    for shape in [Geometry::Polyline, Geometry::Mixed] {
        let interval = 1050;
        // Probe the actual scalar value to construct a representable target
        // exactly at the first junction, without projecting Cartesian data.
        let mut probe = TraversalStatus::default();
        let probe_config = settings(
            interval,
            RetractionDestination::Distance(1.),
            InfeasibleRetractionPolicy::Fault,
        );
        let probe_run = run_partial(shape, probe_config, false, interval + 10, &mut probe);
        assert_eq!(probe_run.outcome, Ok(()));
        let trigger = probe.retraction.unwrap().trigger;
        assert!(
            trigger > 3. + std::f64::consts::PI,
            "{shape:?}: trigger {trigger}, phase {:?}",
            probe.phase
        );
        for target in [0.5, 3.] {
            let mut status = TraversalStatus::default();
            let config = settings(
                interval,
                RetractionDestination::Distance(trigger - target),
                InfeasibleRetractionPolicy::Fault,
            );
            let run = run_partial(shape, config, false, CYCLES, &mut status);
            let result = status.retraction.unwrap();
            assert_eq!(result.nominal, target);
            assert!(!result.fallback);
            check_hold(&run, shape, target);
        }
    }
}

/**
 * A distance beyond the trigger is clamped geometrically to the origin.
 */
#[test]
fn distance_beyond_progress_is_not_a_fallback() {
    let shape = Geometry::Line;
    let mut status = TraversalStatus::default();
    let config = settings(
        TRIGGER,
        RetractionDestination::Distance(100.),
        InfeasibleRetractionPolicy::Fault,
    );
    let run = run_partial(shape, config, false, CYCLES, &mut status);
    let result = status.retraction.unwrap();
    assert!(result.trigger > 0.);
    assert_eq!(result.nominal, 0.);
    assert_eq!(result.effective, 0.);
    assert!(!result.fallback);
    check_hold(&run, shape, 0.);
}

/**
 * A trigger while travelling backwards can still have a feasible bound.
 */
#[test]
fn negative_motion_accepts_a_feasible_partial_return() {
    let interval = 650;
    let shape = Geometry::Line;
    let trigger = trigger_position(shape, interval, true);
    assert!(trigger > 1.5);
    let mut status = TraversalStatus::default();
    let config = settings(
        interval,
        RetractionDestination::Distance(1.5),
        InfeasibleRetractionPolicy::Fault,
    );
    let run = run_partial(shape, config, true, CYCLES, &mut status);
    let result = status.retraction.unwrap();
    assert!(
        (result.trigger - trigger).abs() < 1e-8,
        "worker trigger {}, reference {trigger}",
        result.trigger
    );
    assert!((result.nominal - (trigger - 1.5)).abs() < 1e-8);
    assert!(!result.fallback);
    check_hold(&run, shape, trigger - 1.5);
}

/**
 * An infeasible internal bound faults or explicitly returns to origin.
 */
#[test]
fn negative_motion_obeys_infeasible_policy() {
    let interval = 650;
    let shape = Geometry::Line;
    let trigger = trigger_position(shape, interval, true);
    for policy in [
        InfeasibleRetractionPolicy::Fault,
        InfeasibleRetractionPolicy::ReturnToOrigin,
    ] {
        let mut status = TraversalStatus::default();
        let config = settings(interval, RetractionDestination::Distance(0.001), policy);
        let run = run_partial(shape, config, true, CYCLES, &mut status);
        if matches!(policy, InfeasibleRetractionPolicy::Fault) {
            assert_eq!(
                run.outcome,
                Err(ShutdownError::Motion("RETRACTION_INFEASIBLE"))
            );
            assert!(run.reports.last().unwrap().sample.settled(3));
        } else {
            let result = status.retraction.unwrap();
            assert!(
                (result.trigger - trigger).abs() < 1e-8,
                "worker trigger {}, reference {trigger}",
                result.trigger
            );
            assert!((result.nominal - (trigger - 0.001)).abs() < 1e-8);
            assert_eq!(result.effective, 0.);
            assert!(result.fallback);
            check_hold(&run, shape, 0.);
        }
    }
}

/**
 * A positive distance too small to change the represented trigger is a
 * numerical fault even when origin fallback is enabled.
 */
#[test]
fn unrepresentable_destination_never_falls_back() {
    for policy in [
        InfeasibleRetractionPolicy::Fault,
        InfeasibleRetractionPolicy::ReturnToOrigin,
    ] {
        let mut status = TraversalStatus::default();
        let config = settings(TRIGGER, RetractionDestination::Distance(1e-300), policy);
        let run = run_partial(Geometry::Line, config, false, CYCLES, &mut status);
        assert_eq!(
            run.outcome,
            Err(ShutdownError::Motion("RETRACTION_NUMERICAL"))
        );
        assert!(run.reports.last().unwrap().sample.settled(3));
        assert!(!status.retraction.is_some_and(|r| r.fallback));
    }
}

/**
 * Invalid distances are rejected before the worker starts.
 */
#[test]
fn invalid_distances_leave_status_unchanged() {
    let sample = stationary();
    for distance in [0., -0., -1., f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut status = TraversalStatus {
            elapsed: Duration::from_secs(1),
            ..Default::default()
        };
        let original = status;
        let config = settings(
            TRIGGER,
            RetractionDestination::Distance(distance),
            InfeasibleRetractionPolicy::Fault,
        );
        assert!(
            source(&sample, Geometry::Line)
                .with_timed_traversal(config, &mut status)
                .is_err()
        );
        assert_eq!(status.elapsed, original.elapsed);
        assert_eq!(status.phase, original.phase);
    }
}

/**
 * A stale or missing process value on the first eligible resume must
 * leave the confirmed floor in place, even with zero dwell.
 */
#[test]
fn partial_resume_requires_a_fresh_input() {
    let shape = Geometry::Line;
    let mut config = settings(
        TRIGGER,
        RetractionDestination::Distance(1.),
        InfeasibleRetractionPolicy::Fault,
    );
    let mut probe = TraversalStatus::default();
    let trace = run_partial(shape, config, false, CYCLES, &mut probe);
    let hold = trace
        .commands
        .iter()
        .position(|batch| batch == trace.commands.last().unwrap())
        .unwrap();
    assert!(hold > TRIGGER);
    for dwell in [0, 4] {
        config.periodic.as_mut().unwrap().dwell = configuration().cycle * dwell;
        let resume = hold as u64 + 1 + u64::from(dwell);
        for stale in [false, true] {
            let mut status = TraversalStatus::default();
            let run = run_with_inputs(
                configuration(),
                CYCLES,
                |sample| {
                    source(sample, shape)
                        .with_timed_traversal(config, &mut status)
                        .unwrap()
                },
                |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
                move |exchange| {
                    if exchange != resume {
                        signal(exchange, 1.)
                    } else if stale {
                        signal(exchange - 1, -1.)
                    } else {
                        crate::cycle::reactive::tests::Stimulus::new(exchange)
                    }
                },
            );
            assert_eq!(run.outcome, Err(ShutdownError::Motion("INVALID_INPUT")));
            assert_eq!(status.dwell_elapsed, configuration().cycle * dwell);
            assert_eq!(status.elapsed, configuration().cycle * TRIGGER as u32);
            assert!(!status.retraction.unwrap().dwell_complete);
            assert!(
                run.commands[hold..]
                    .iter()
                    .all(|batch| *batch == trace.commands[hold])
            );
        }
    }
}
