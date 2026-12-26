//! Compare cyclic feedback control with externally requested geometric motion.

mod external;

use super::{INITIAL, limits, run_execution, run_with_inputs};
use crate::{
    Axis, Execution, Limits,
    cycle::reactive::tests::Stimulus,
    cycle::{Action, Sample, reactive::ReactivePath},
};
use boundless_runtime::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, PathElement,
};
use std::{f64::consts::FRAC_PI_2, time::Duration};

#[derive(Clone, Copy, Debug)]
pub(super) enum Geometry {
    Line,
    Polyline,
    Arc,
    Circle,
    Mixed,
}

/**
 * Match the period used by the geometric playback tests.
 */
fn configuration() -> Limits {
    Limits {
        cycle: Duration::from_millis(4),
        ..limits()
    }
}

/**
 * Bind each geometry to the same reordered machine, holding Z.
 */
pub(super) fn source(sample: &Sample, geometry: Geometry) -> ReactivePath {
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let point = |x, y| space.position([x, y]).unwrap();
    let line = |a, b| LinearPath::new(a, b).unwrap();
    let bounds = AxisKinematicLimits::new(
        space.clone(),
        [AxisKinematicLimit::new(Some(4.), Some(8.), Some(8.), Some(40.)).unwrap(); 2],
    )
    .unwrap();
    let period = configuration().cycle;
    let approve = |owned: crate::AxisOwnership| owned.indices().eq([1, 2]);
    match geometry {
        Geometry::Line => ReactivePath::on_line(
            &axes,
            line(point(-20., 11.), point(-24., 17.)),
            &bounds,
            period,
            sample,
            approve,
        ),
        Geometry::Polyline => ReactivePath::on_polyline(
            &axes,
            [
                line(point(-20., 11.), point(-20., 14.)),
                line(point(-20., 14.), point(-24., 14.)),
                line(point(-24., 14.), point(-24., 17.)),
            ],
            &bounds,
            period,
            sample,
            approve,
        ),
        Geometry::Arc => ReactivePath::on_arc(
            &axes,
            CircularArc::new(point(-23., 11.), [0, 1], 3., 0., 2. * FRAC_PI_2).unwrap(),
            &bounds,
            period,
            sample,
            approve,
        ),
        Geometry::Circle => ReactivePath::on_arc(
            &axes,
            CircularArc::new(point(-23., 11.), [0, 1], 3., 0., std::f64::consts::TAU).unwrap(),
            &bounds,
            period,
            sample,
            approve,
        ),
        Geometry::Mixed => ReactivePath::on_geometric_path(
            &axes,
            [
                PathElement::Line(line(point(-20., 11.), point(-20., 14.))),
                PathElement::Arc(
                    CircularArc::new(point(-22., 14.), [0, 1], 2., 0., FRAC_PI_2).unwrap(),
                ),
                PathElement::Line(line(point(-22., 16.), point(-25., 16.))),
            ],
            &bounds,
            period,
            sample,
            approve,
        ),
    }
    .unwrap()
}

/**
 * Request both endpoints, reverse in the interior, then retrace the path.
 */
fn target(exchange: u64) -> f64 {
    match exchange {
        0..1800 => 3.,
        1800..3600 => -3.,
        3600..4300 => 3.,
        4300..5000 => -3.,
        5000..6800 => 3.,
        _ => -3.,
    }
}

/**
 * Sample the programmed request independently of the action channel.
 */
fn inputs(exchange: u64) -> Stimulus {
    let mut inputs = Stimulus::new(exchange);
    inputs.numeric[0] = Some(target(exchange));
    inputs
}

/**
 * Every exchanged reference must match the same sequence of external targets.
 */
#[test]
fn cyclic_geometry_matches_external_requests() {
    for (geometry, end) in [
        (Geometry::Line, [-24., 17.]),
        (Geometry::Polyline, [-24., 17.]),
        (Geometry::Arc, [-26., 11.]),
        (Geometry::Mixed, [-25., 16.]),
    ] {
        let external = run_execution(
            configuration(),
            9300,
            |sample| source(sample, geometry),
            |tick, _, _| {
                Ok(match tick {
                    9000 => Some(Action::Stop),
                    t if t < 9000 => Some(Action::Start(target(t as u64))),
                    _ => None,
                })
            },
        );
        let cyclic = run_with_inputs(
            configuration(),
            9300,
            |sample| {
                source(sample, geometry)
                    .with_control(0, |value, _| Ok(value))
                    .unwrap()
            },
            |tick, _, _| {
                Ok(match tick {
                    1 => Some(Action::Start(())),
                    9000 => Some(Action::Stop),
                    _ => None,
                })
            },
            inputs,
        );
        assert_eq!(external.outcome, Ok(()), "{geometry:?}");
        assert_eq!(cyclic.outcome, Ok(()), "{geometry:?}");
        assert!(cyclic.reports.iter().any(|r| r.state == Execution::Stopped));
        assert_eq!(
            cyclic.commands.len(),
            external.commands.len(),
            "{geometry:?}"
        );
        for (tick, (actual, expected)) in cyclic.commands.iter().zip(&external.commands).enumerate()
        {
            assert_eq!(actual, expected, "{geometry:?}, exchange {}", tick + 1);
            assert_eq!(actual[0].position, INITIAL[0]);
            assert_eq!(actual[0].velocity, 0.);
            assert!(
                actual
                    .iter()
                    .all(|c| c.position.is_finite() && c.velocity.is_finite())
            );
        }
        let far = cyclic.commands[1798];
        assert!((far[1].position - end[0]).abs() < 1e-8, "{geometry:?}");
        assert!((far[2].position - end[1]).abs() < 1e-8, "{geometry:?}");
        assert_eq!(far[1].velocity, 0.);
        assert_eq!(far[2].velocity, 0.);
        let home = cyclic.commands[3598];
        assert!((home[1].position - INITIAL[1]).abs() < 1e-8, "{geometry:?}");
        assert!((home[2].position - INITIAL[2]).abs() < 1e-8, "{geometry:?}");
        assert_eq!(home[1].velocity, 0.);
        assert_eq!(home[2].velocity, 0.);
    }
}

/**
 * A Z update cannot retarget XY and an XY reversal cannot retarget Z.
 * Verify every owned slot against the two independently run sources.
 */
#[test]
fn composite_preserves_independent_targets() {
    let config = configuration();
    let cycles = 4000;
    let path = |sample: &Sample| {
        source(sample, Geometry::Mixed)
            .with_control(0, |value, _| Ok(value))
            .unwrap()
    };
    let peer = |sample: &Sample| super::Reactive::new(0, 3, config, sample).unwrap();
    let xy = run_with_inputs(
        config,
        cycles,
        path,
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        inputs,
    );
    let z = run_execution(config, cycles, peer, |tick, _, _| {
        Ok(match tick {
            1 => Some(Action::Start(1.)),
            900 => Some(Action::Start(-1.)),
            _ => None,
        })
    });
    let pair = run_with_inputs(
        config,
        cycles,
        |sample| {
            crate::Composite::new(path(sample), peer(sample), &sample.command[..3], |a, b| {
                a.indices().eq([1, 2]) && b.indices().eq([0])
            })
            .unwrap()
        },
        |tick, _, _| {
            Ok(match tick {
                1 => Some(Action::Start((Some(()), Some(1.)))),
                900 => Some(Action::Start((None, Some(-1.)))),
                _ => None,
            })
        },
        inputs,
    );
    assert_eq!(xy.outcome, Ok(()));
    assert_eq!(z.outcome, Ok(()));
    assert_eq!(pair.outcome, Ok(()));
    for n in 0..cycles {
        assert_eq!(pair.commands[n][0], z.commands[n][0]);
        assert_eq!(&pair.commands[n][1..], &xy.commands[n][1..]);
    }
}
