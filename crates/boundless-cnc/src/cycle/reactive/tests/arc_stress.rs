//! Stress circular paths through the real cyclic worker and allocation guard.

use super::{INITIAL, limits, run_execution};
use crate::{
    Axis, Composite, Execution, Setpoint,
    cycle::{
        Action, Sample,
        reactive::{Reactive, ReactivePath},
    },
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc};
use std::f64::consts::TAU;

const TICKS: usize = 10_000;

/**
 * Use ten radii and four signed angular extents across the trials.
 */
fn geometry(run: usize) -> (f64, f64) {
    let radius = 0.2 + (run % 10) as f64 * 0.06;
    let sweep_magnitude = match run % 4 {
        0 => TAU,
        1 => 1.5 * std::f64::consts::PI,
        2 => std::f64::consts::PI,
        _ => 0.75 * std::f64::consts::PI,
    };
    let direction = if run.is_multiple_of(2) { 1. } else { -1. };
    (radius, direction * sweep_magnitude)
}

/**
 * Map a circular path on machine Y/Z to non-contiguous slots and compose an
 * independent X source. Vary radius, sweep and direction between runs.
 */
fn pair(sample: &Sample, run: usize) -> Composite<ReactivePath, Reactive> {
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let (radius, sweep) = geometry(run);
    let space = AxisSpace::builder()
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    // Keep the start fixed at (Y=11, Z=7) as radius changes.
    let center = space.position([11. - radius, 7.]).unwrap();
    let arc = CircularArc::new(center, [0, 1], radius, 0.0, sweep).unwrap();
    let bound = AxisKinematicLimit::new(Some(2.), Some(20.), None, Some(200.)).unwrap();
    let bounds = AxisKinematicLimits::new(space, [bound; 2]).unwrap();
    let path = ReactivePath::on_arc(&axes, arc, &bounds, limits().cycle, sample, |owned| {
        owned.indices().eq([0, 2])
    })
    .unwrap();
    let peer = Reactive::new(1, 3, limits(), sample).unwrap();
    Composite::new(path, peer, &sample.command[..3], |a, b| {
        a.indices().eq([0, 2]) && b.indices().eq([1])
    })
    .unwrap()
}

/**
 * Verify finite references, circle membership, machine limits and X ownership.
 * Check every point against the finite programmed sweep and count settled
 * visits to its known endpoints, including coincident full-circle endpoints.
 */
fn verify(commands: &[[Setpoint; 3]], run: usize) {
    let (radius, sweep) = geometry(run);
    let center_y = 11. - radius;
    let sweep_sign = sweep.signum();
    let end_y = center_y + radius * sweep.cos();
    let end_z = 7. + radius * sweep.sin();
    let mut previous = INITIAL.map(|position| Setpoint {
        position,
        velocity: 0.,
    });
    let mut acceleration = [0.; 3];
    let mut moving_peer = false;
    let mut reversals = 0;
    let mut last_sign = 0.;
    // The exchanged references immediately before both reversal requests
    // must have settled at opposite scalar ends, even for a full turn.
    for (tick, expected_y, expected_z) in [(4800, end_y, end_z), (7800, 11., 7.)] {
        let [z, _, y] = commands[tick - 1];
        assert!((y.position - expected_y).hypot(z.position - expected_z) <= 1e-12);
        assert_eq!((y.velocity, z.velocity), (0., 0.));
    }
    for batch in commands {
        let [z, x, y] = *batch;
        assert!(z.position.is_finite() && y.position.is_finite());
        let radial_error = ((y.position - center_y).powi(2) + (z.position - 7.).powi(2)).sqrt();
        assert!(
            (radial_error - radius).abs() <= 1e-12,
            "radial error {radial_error}, radius {radius}"
        );
        let angle = ((z.position - 7.).atan2(y.position - center_y) * sweep_sign).rem_euclid(TAU);
        assert!(
            sweep.abs() == TAU || angle <= sweep.abs() + 1e-12,
            "position lies beyond programmed sweep: angle={angle}, sweep={sweep}"
        );
        assert!(z.velocity.abs() <= 2. + 1e-8 && y.velocity.abs() <= 2. + 1e-8);
        let radial_y = (y.position - center_y) / radius;
        let radial_z = (z.position - 7.) / radius;
        let scalar_velocity = (-radial_z * y.velocity + radial_y * z.velocity) * sweep_sign;
        if scalar_velocity.abs() > 1e-7 {
            let scalar_sign = if scalar_velocity > 0. { 1. } else { -1. };
            if last_sign != 0. && scalar_sign != last_sign {
                reversals += 1;
            }
            last_sign = scalar_sign;
            moving_peer |= x.velocity != 0.;
        }
        for axis in 0..3 {
            let (v, a, j) = if axis == 1 {
                (4., 8., 40.)
            } else {
                (2., 20., 200.)
            };
            let now = batch[axis];
            let old = previous[axis];
            assert!(now.position.is_finite() && now.velocity.is_finite());
            assert!(now.velocity.abs() <= v + 1e-8);
            assert!((now.position - old.position - old.velocity * 0.001).abs() <= a * 5e-7 + 1e-12);
            let next = (now.velocity - old.velocity) * 1000.;
            assert!(next.abs() <= a + 1e-7);
            assert!((next - acceleration[axis]).abs() <= j * 0.001 + 1e-7);
            acceleration[axis] = next;
        }
        previous = *batch;
    }
    assert!(reversals >= 2, "expected repeated direction changes");
    assert!(moving_peer, "independent X source never moved");
}

/**
 * Repeat varied geometries while each worker checks steady-state heap use.
 */
fn exercise(runs: usize) {
    for run in 0..runs {
        let result = run_execution(
            limits(),
            TICKS,
            move |sample| pair(sample, run),
            move |tick, _, _| {
                let magnitude = 1.7 + ((tick * 37 + run * 13) % 30) as f64 / 100.;
                let direction = match tick {
                    1..4_800 => 1.,
                    4_800..7_800 => -1.,
                    _ => 1.,
                };
                Ok(match tick {
                    150 => Some(Action::Pause),
                    950 => Some(Action::Resume),
                    9_100 => Some(Action::Stop),
                    151..950 | 9_101.. => None,
                    _ => Some(Action::Start((
                        Some(direction * magnitude),
                        Some(if tick.is_multiple_of(2) { 0.7 } else { -0.6 }),
                    ))),
                })
            },
        );
        assert_eq!(result.outcome, Ok(()));
        assert!(result.commands.len() >= TICKS);
        let mut states = result.reports.iter().map(|report| report.state);
        for expected in [
            Execution::Running,
            Execution::Pausing,
            Execution::Paused,
            Execution::Running,
            Execution::Stopping,
            Execution::Stopped,
        ] {
            assert!(
                states.any(|state| state == expected),
                "missing {expected:?}"
            );
        }
        verify(&result.commands, run);
    }
}

/**
 * Exercise a full revolution in the default suite.
 */
#[test]
fn circular_worker_stress_smoke() {
    exercise(1);
}

/**
 * Run one million exchanges through the cyclic owner with varied arc fixtures.
 */
#[test]
#[ignore = "release stress"]
fn million_circular_worker_exchanges() {
    exercise(100);
}
