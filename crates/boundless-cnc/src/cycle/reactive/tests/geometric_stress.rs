//! Exercise mixed paths through the real worker with the shared heap guard.

mod cyclic;
mod external;
mod partial;
mod periodic;
mod sequence;
mod timed;

use super::{INITIAL, limits, run_execution};
use crate::{
    Axis, Composite, Execution, Setpoint,
    cycle::{
        Action, Sample,
        reactive::{Reactive, ReactivePath},
    },
};
use boundless_runtime::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, PathElement,
};
use std::f64::consts::{FRAC_PI_2, TAU};

const TICKS: usize = 16_000;
const DT: f64 = 0.001;
const EPS: f64 = 2e-10;

/**
 * Select two machine slots for the path and the remaining slot for a peer.
 * The geometry uses a different coordinate order from the machine.
 */
fn plane(run: usize) -> ([usize; 2], usize) {
    if run.is_multiple_of(2) {
        ([2, 0], 1)
    } else {
        ([1, 2], 0)
    }
}

/**
 * Independent descriptions in the programmed plane, used only after the
 * worker has returned. Distances are measured along each original element.
 */
#[derive(Clone, Copy)]
enum Piece {
    Line([f64; 2], [f64; 2]),
    Arc {
        center: [f64; 2],
        radius: f64,
        sweep: f64,
    },
}

impl Piece {
    /**
     * Return the programmed scalar length.
     */
    fn length(self) -> f64 {
        match self {
            Self::Line(a, b) => (b[0] - a[0]).hypot(b[1] - a[1]),
            Self::Arc { radius, sweep, .. } => radius * sweep.abs(),
        }
    }

    /**
     * Offer projected distances and tangents, including both endpoints of a
     * full turn. The caller selects the candidate near the previous scalar.
     */
    fn candidates(self, point: [f64; 2], mut offer: impl FnMut(f64, [f64; 2], [f64; 2])) {
        match self {
            Self::Line(a, b) => {
                let length = self.length();
                let tangent = [(b[0] - a[0]) / length, (b[1] - a[1]) / length];
                let s = ((point[0] - a[0]) * tangent[0] + (point[1] - a[1]) * tangent[1])
                    .clamp(0., length);
                offer(s, [a[0] + s * tangent[0], a[1] + s * tangent[1]], tangent);
            }
            Self::Arc {
                center,
                radius,
                sweep,
            } => {
                let sign = sweep.signum();
                let angle =
                    ((point[1] - center[1]).atan2(point[0] - center[0]) * sign).rem_euclid(TAU);
                for distance in [0., (angle * radius).min(self.length()), self.length()] {
                    let (sin, cos) = (sign * distance / radius).sin_cos();
                    offer(
                        distance,
                        [center[0] + radius * cos, center[1] + radius * sin],
                        [-sign * sin, sign * cos],
                    );
                }
            }
        }
    }
}

/**
 * Build connected lines, a full circle, a different radius arc and two
 * further collinear lines. Alternate directions and plane choices by run.
 */
fn geometry(run: usize) -> (AxisSpace, [PathElement; 6], [Piece; 6]) {
    let (slots, _) = plane(run);
    let names = ["Z", "X", "Y"];
    let space = AxisSpace::builder()
        .linear(names[slots[0]])
        .linear(names[slots[1]])
        .build()
        .unwrap();
    let start = [INITIAL[slots[0]], INITIAL[slots[1]]];
    let middle = [start[0] + 0.125, start[1]];
    let join = [start[0] + 0.25, start[1]];
    let r = if run % 4 < 2 { 0.125 } else { 0.25 };
    let r2 = if r == 0.125 { 0.25 } else { 0.125 };
    let sign = if run % 4 < 2 { 1. } else { -1. };
    let center = [join[0] - r, join[1]];
    let center2 = [join[0] - r2, join[1]];
    let point = |p: [f64; 2]| space.position(p).unwrap();
    let line = |a, b| LinearPath::new(point(a), point(b)).unwrap();
    let circle = CircularArc::new(point(center), [0, 1], r, 0., sign * TAU).unwrap();
    let arc = CircularArc::new(point(center2), [0, 1], r2, 0., -sign * FRAC_PI_2).unwrap();
    let end = [center2[0], center2[1] - sign * r2];
    let next = [end[0] - 0.125, end[1]];
    let last = [end[0] - 0.25, end[1]];
    let elements = [
        PathElement::Line(line(start, middle)),
        PathElement::Line(line(middle, join)),
        PathElement::Arc(circle),
        PathElement::Arc(arc),
        PathElement::Line(line(end, next)),
        PathElement::Line(line(next, last)),
    ];
    let pieces = [
        Piece::Line(start, middle),
        Piece::Line(middle, join),
        Piece::Arc {
            center,
            radius: r,
            sweep: sign * TAU,
        },
        Piece::Arc {
            center: center2,
            radius: r2,
            sweep: -sign * FRAC_PI_2,
        },
        Piece::Line(end, next),
        Piece::Line(next, last),
    ];
    (space, elements, pieces)
}

/**
 * Prepare the mixed path on its selected machine slots.
 */
fn path(sample: &Sample, run: usize) -> ReactivePath {
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let (slots, peer_slot) = plane(run);
    let (space, elements, _) = geometry(run);
    let bound = AxisKinematicLimit::new(Some(2.), Some(20.), None, Some(200.)).unwrap();
    let bounds = AxisKinematicLimits::new(space, [bound; 2]).unwrap();
    ReactivePath::on_geometric_path(&axes, elements, &bounds, limits().cycle, sample, |owned| {
        owned.owns(slots[0]) && owned.owns(slots[1]) && !owned.owns(peer_slot)
    })
    .unwrap()
}

/**
 * Reserve the union of the mixed path slots for either control mode.
 */
fn pair(sample: &Sample, run: usize) -> Composite<ReactivePath, Reactive> {
    let (slots, peer_slot) = plane(run);
    let path = path(sample, run);
    let peer = Reactive::new(peer_slot, 3, limits(), sample).unwrap();
    Composite::new(path, peer, &sample.command[..3], |a, b| {
        a.owns(slots[0]) && a.owns(slots[1]) && b.indices().eq([peer_slot])
    })
    .unwrap()
}

/**
 * Project each exchanged command onto the programmed pieces. Restrict the
 * search to reachable scalar distances so coincident positions cannot hide
 * a jump, a wrap or a reversal on the wrong element.
 */
fn verify(commands: &[[Setpoint; 3]], run: usize, full_fixture: bool) {
    let (slots, peer) = plane(run);
    let (_, _, pieces) = geometry(run);
    let total: f64 = pieces.iter().map(|p| p.length()).sum();
    let mut previous = INITIAL.map(|position| Setpoint {
        position,
        velocity: 0.,
    });
    let mut acceleration = [0.; 3];
    let mut scalar = 0.;
    let mut direction = 0.;
    let mut reversals = 0;
    let mut visited = [false; 6];
    let mut peer_moving = false;
    for (tick, batch) in commands.iter().enumerate() {
        let point = slots.map(|i| batch[i].position);
        let velocity = slots.map(|i| batch[i].velocity);
        let mut best: Option<(f64, f64, usize, f64)> = None;
        let mut offset = 0.;
        for (index, piece) in pieces.iter().copied().enumerate() {
            piece.candidates(point, |local, position, tangent| {
                let s = offset + local;
                if (s - scalar).abs() > 3. * DT + EPS {
                    return;
                }
                let error = (point[0] - position[0]).hypot(point[1] - position[1]);
                let speed = velocity[0] * tangent[0] + velocity[1] * tangent[1];
                let velocity_error =
                    (velocity[0] - tangent[0] * speed).hypot(velocity[1] - tangent[1] * speed);
                let score = error + velocity_error * DT;
                if best.is_none_or(|(old, _, _, _)| score < old) {
                    best = Some((score, s, index, speed));
                }
            });
            offset += piece.length();
        }
        let (error, s, index, speed) = best.expect("no reachable geometric reference");
        assert!(
            error < EPS,
            "run {run} tick {tick}: geometric error {error}, s {scalar}"
        );
        assert!(
            (s - scalar - speed * DT).abs() <= 20. * DT * DT / 2. + EPS,
            "run {run} tick {tick}: scalar discontinuity {scalar} -> {s}, speed {speed}"
        );
        if speed.abs() > 1e-7 {
            if direction * speed < 0. {
                reversals += 1;
            }
            direction = speed.signum();
            visited[index] = true;
            peer_moving |= batch[peer].velocity != 0.;
        }
        scalar = s;
        if full_fixture && tick == 6_499 {
            assert!(
                (s - total).abs() < EPS && speed.abs() < EPS,
                "did not reach end: {s}/{total}"
            );
        }
        if full_fixture && tick == 12_999 {
            assert!(
                s.abs() < EPS && speed.abs() < EPS,
                "did not return to start: {s}"
            );
        }
        for axis in 0..3 {
            let (v, a, j) = if axis == peer {
                (4., 8., 40.)
            } else {
                (2., 20., 200.)
            };
            let now = batch[axis];
            let old = previous[axis];
            assert!(now.position.is_finite() && now.velocity.is_finite());
            assert!(now.velocity.abs() <= v + EPS);
            assert!(
                (now.position - old.position - old.velocity * DT).abs() <= a * DT * DT / 2. + EPS,
                "run {run} tick {tick} axis {axis}: position step"
            );
            let next = (now.velocity - old.velocity) / DT;
            assert!(next.abs() <= a + 1e-7, "axis {axis}: acceleration {next}");
            assert!(
                (next - acceleration[axis]).abs() <= j * DT + 1e-7,
                "run {run} tick {tick} axis {axis}: jerk"
            );
            acceleration[axis] = next;
        }
        previous = *batch;
    }
    if full_fixture {
        assert!(visited.into_iter().all(|v| v), "not all elements visited");
        assert!(reversals >= 2 && peer_moving);
    }
}

/**
 * Run bounded traces with deterministic frequent updates, controlled pauses,
 * reversals, endpoint holds and stop. The bus checks all heap counters.
 */
fn exercise(runs: usize) -> Vec<[Setpoint; 3]> {
    let mut first = Vec::new();
    for run in 0..runs {
        let result = run_execution(
            limits(),
            TICKS,
            move |sample| pair(sample, run),
            move |tick, _, _| {
                let magnitude = 1.7 + ((tick * 37 + run * 13) % 30) as f64 / 100.;
                let direction = match tick {
                    0..6_500 => 1.,
                    6_500..13_000 => -1.,
                    _ if (tick / 173).is_multiple_of(2) => 1.,
                    _ => -1.,
                };
                Ok(match tick {
                    150 | 2_200 | 7_400 => Some(Action::Pause),
                    950 | 3_000 | 8_200 => Some(Action::Resume),
                    15_500 => Some(Action::Stop),
                    151..950 | 2_201..3_000 | 7_401..8_200 | 15_501.. => None,
                    _ => Some(Action::Start((
                        Some(direction * magnitude),
                        Some(if tick.is_multiple_of(2) { 0.7 } else { -0.6 }),
                    ))),
                })
            },
        );
        verify_run(&result, run);
        if run == 0 {
            first = result.commands;
        }
    }
    first
}

/**
 * Replay the same fixture independently and compare every exchanged command.
 */
#[test]
fn mixed_worker_replay() {
    assert_eq!(exercise(1), exercise(1));
}

/**
 * Run at least one million exchanges across both plane choices.
 */
#[test]
#[ignore = "release stress"]
fn million_geometric_worker_exchanges() {
    exercise(64);
}

/**
 * Check every pause and resume, terminal state and kinematic trace for
 * either choice of velocity authority.
 */
fn verify_run(result: &super::Run, run: usize) {
    assert_eq!(result.outcome, Ok(()));
    assert!(result.commands.len() >= TICKS);
    let mut states = result.reports.iter().map(|report| report.state);
    for expected in [
        Execution::Running,
        Execution::Pausing,
        Execution::Paused,
        Execution::Running,
        Execution::Pausing,
        Execution::Paused,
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
    verify(&result.commands, run, true);
}
