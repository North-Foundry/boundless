//! Exercise the real composite worker and the shared cyclic allocation guard.

use super::{INITIAL, limits, run_execution};
use crate::{
    Axis, Composite, Execution, Setpoint,
    cycle::{
        Action, Sample,
        reactive::{Reactive, ReactivePath},
    },
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath};

const TICKS: usize = 10_000;

/**
 * Two non-contiguous machine slots follow a dogleg while X moves independently.
 */
fn pair(sample: &Sample) -> Composite<ReactivePath, Reactive> {
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let space = AxisSpace::builder()
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let points = [[11., 7.], [11.3, 7.], [11.3, 7.4], [11.6, 7.4]];
    let lines = points.windows(2).map(|p| {
        LinearPath::new(space.position(p[0]).unwrap(), space.position(p[1]).unwrap()).unwrap()
    });
    let bound = AxisKinematicLimit::new(Some(2.), Some(20.), None, Some(200.)).unwrap();
    let bounds = AxisKinematicLimits::new(space.clone(), [bound; 2]).unwrap();
    let source =
        ReactivePath::on_polyline(&axes, lines, &bounds, limits().cycle, sample, |owned| {
            owned.indices().eq([0, 2])
        })
        .unwrap();
    let peer = Reactive::new(1, 3, limits(), sample).unwrap();
    Composite::new(source, peer, &sample.command[..3], |a, b| {
        a.indices().eq([0, 2]) && b.indices().eq([1])
    })
    .unwrap()
}

/**
 * Check every exchanged position, velocity and finite-difference derivative.
 * Exact stationary axes identify each original segment without a nearest-point search.
 */
fn verify(commands: &[[Setpoint; 3]]) {
    let mut previous = INITIAL.map(|position| Setpoint {
        position,
        velocity: 0.,
    });
    let mut acceleration = [0.; 3];
    let mut turns = 0;
    let mut sign = 0.;
    let mut peer_moving = false;
    for (tick, &batch) in commands.iter().enumerate() {
        let [z, x, y] = batch;
        assert!(
            (z.position == 7. && (11.0..=11.3).contains(&y.position) && z.velocity == 0.)
                || (y.position == 11.3 && (7.0..=7.4).contains(&z.position) && y.velocity == 0.)
                || (z.position == 7.4 && (11.3..=11.6).contains(&y.position) && z.velocity == 0.)
        );
        let velocity = y.velocity + z.velocity;
        if velocity != 0. {
            if sign != 0. && velocity.signum() != sign {
                turns += 1;
            }
            sign = velocity.signum();
            peer_moving |= x.velocity != 0.;
        }
        for axis in 0..3 {
            let (v, a, j) = if axis == 1 {
                (4., 8., 40.)
            } else {
                (2., 20., 200.)
            };
            let now = batch[axis];
            let old = previous[axis];
            assert!(now.velocity.is_finite() && now.position.is_finite());
            assert!(now.velocity.abs() <= v + 1e-10);
            assert!((now.position - old.position - old.velocity * 0.001).abs() <= a * 5e-7 + 1e-12);
            let next = (now.velocity - old.velocity) * 1000.;
            assert!(next.abs() <= a + 1e-8);
            assert!((next - acceleration[axis]).abs() <= j * 0.001 + 1e-8);
            acceleration[axis] = next;
        }
        if (800..950).contains(&tick) {
            assert_eq!(batch, previous);
        }
        previous = batch;
    }
    assert!(turns >= 5 && peer_moving);
    for (tick, end) in [
        (2399, true),
        (3699, false),
        (4999, true),
        (6299, false),
        (7599, true),
        (8899, false),
    ] {
        let [z, _, y] = commands[tick];
        assert_eq!(
            (z.position, y.position),
            if end { (7.4, 11.6) } else { (7., 11.) }
        );
        assert_eq!((z.velocity, y.velocity), (0., 0.));
    }
}

/**
 * Repeat bounded runs so the trace capacity stays independent of total duration.
 * The simulated bus checks all three heap counters through shutdown braking.
 */
fn exercise(runs: usize) {
    for run in 0..runs {
        let result = run_execution(limits(), TICKS, pair, move |tick, _, _| {
            let magnitude = 1.65 + ((tick * 37 + run * 13) % 70) as f64 / 100.;
            let sign = if tick < 2400 || (tick - 2400) / 1300 % 2 == 1 {
                1.
            } else {
                -1.
            };
            let peer = if tick < 4500 { 0.6 } else { -0.5 };
            Ok(match tick {
                150 => Some(Action::Pause),
                950 => Some(Action::Resume),
                9100 => Some(Action::Stop),
                151..950 | 9101.. => None,
                _ => Some(Action::Start((Some(sign * magnitude), Some(peer)))),
            })
        });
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
        verify(&result.commands);
    }
}

/**
 * Keep the full scenario in the ordinary regression suite.
 */
#[test]
fn composite_round_trips() {
    exercise(1);
}

/**
 * Verify at least one million real worker exchanges in release builds.
 */
#[test]
#[ignore = "release stress"]
fn million_polyline_exchanges() {
    exercise(100);
}

/**
 * An invalid live input to either child brakes both before the terminal report.
 */
#[test]
fn coordinated_invalid_target() {
    for invalid in [(Some(f64::NAN), None), (None, Some(f64::INFINITY))] {
        let result = run_execution(limits(), 1000, pair, move |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((Some(1.), Some(0.5)))),
                180 => Some(Action::Start(invalid)),
                _ => None,
            })
        });
        assert_eq!(
            result.outcome,
            Err(crate::ShutdownError::Motion("INVALID_REQUEST"))
        );
        assert!(result.commands[180][1].velocity > 0. && result.commands[180][2].velocity > 0.);
        assert!(
            result
                .reports
                .iter()
                .any(|r| r.state == Execution::Stopping)
        );
        let terminal = result.reports.last().unwrap();
        assert_eq!(terminal.state, Execution::Faulted);
        assert!(terminal.sample.settled(3));
    }
}
