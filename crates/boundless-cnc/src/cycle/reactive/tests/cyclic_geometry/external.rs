//! Exercise normalized external requests on the real cyclic geometry worker.

use super::{Geometry, configuration, source};
use crate::{
    Axis, Execution,
    cycle::reactive::tests::Stimulus,
    cycle::reactive::tests::signal,
    cycle::{Action, Sample, reactive::ReactivePath},
    external_control_workload::Scale,
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

#[derive(Clone, Copy)]
enum Piece {
    Line([f64; 2], [f64; 2]),
    Arc([f64; 2], f64, f64),
}

/**
 * Describe the programmed geometry independently of the motion tracker.
 */
fn pieces(geometry: Geometry) -> Vec<Piece> {
    use Piece::{Arc, Line};
    match geometry {
        Geometry::Line => vec![Line([-20., 11.], [-24., 17.])],
        Geometry::Polyline => vec![
            Line([-20., 11.], [-20., 14.]),
            Line([-20., 14.], [-24., 14.]),
            Line([-24., 14.], [-24., 17.]),
        ],
        Geometry::Arc => vec![Arc([-23., 11.], 3., PI)],
        Geometry::Circle => vec![Arc([-23., 11.], 3., TAU)],
        Geometry::Mixed => vec![
            Line([-20., 11.], [-20., 14.]),
            Arc([-22., 14.], 2., FRAC_PI_2),
            Line([-22., 16.], [-25., 16.]),
        ],
    }
}

impl Piece {
    /**
     * Return length in millimeters.
     */
    fn length(self) -> f64 {
        match self {
            Self::Line(a, b) => (b[0] - a[0]).hypot(b[1] - a[1]),
            Self::Arc(_, radius, sweep) => radius * sweep,
        }
    }

    /**
     * Project a command onto this finite piece, returning distance and local travel.
     */
    fn project(self, point: [f64; 2]) -> (f64, f64) {
        match self {
            Self::Line(a, b) => {
                let length = self.length();
                let direction = [(b[0] - a[0]) / length, (b[1] - a[1]) / length];
                let along = ((point[0] - a[0]) * direction[0] + (point[1] - a[1]) * direction[1])
                    .clamp(0., length);
                let error = (point[0] - a[0] - along * direction[0])
                    .hypot(point[1] - a[1] - along * direction[1]);
                (error, along)
            }
            Self::Arc(center, radius, sweep) => {
                let dx = point[0] - center[0];
                let dy = point[1] - center[1];
                let angle = dy.atan2(dx).rem_euclid(TAU);
                let radial_error = (dx.hypot(dy) - radius).abs();
                if angle <= sweep {
                    (radial_error, radius * angle)
                } else {
                    let end_error = (dx - radius * sweep.cos()).hypot(dy - radius * sweep.sin());
                    let start_error = (dx - radius).hypot(dy);
                    if start_error < end_error {
                        (start_error, 0.)
                    } else {
                        (end_error, radius * sweep)
                    }
                }
            }
        }
    }
}

/**
 * Recover scalar travel from the nearest geometry, resolving shared endpoints
 * and the two ends of a full circle by continuity with the previous sample.
 */
fn travel(path: &[Piece], point: [f64; 2], previous: f64) -> f64 {
    let mut offset = 0.;
    let mut best = (f64::INFINITY, 0.);
    for &piece in path {
        let (error, local) = piece.project(point);
        let mut scalar = offset + local;
        if let Piece::Arc(_, _, sweep) = piece
            && sweep == TAU
            && local < 1e-8
            && (offset + piece.length() - previous).abs() < (scalar - previous).abs()
        {
            scalar = offset + piece.length();
        }
        if error < best.0 - 1e-9
            || ((error - best.0).abs() <= 1e-9
                && (scalar - previous).abs() < (best.1 - previous).abs())
        {
            best = (error, scalar);
        }
        offset += piece.length();
    }
    assert!(best.0 < 1e-8, "off path: {point:?}, error {}", best.0);
    best.1
}

/**
 * Check that the axis velocities share a tangent to a piece at the command.
 */
fn check_tangent(path: &[Piece], batch: &[crate::Setpoint; 3]) {
    let point = [batch[1].position, batch[2].position];
    let velocity = [batch[1].velocity, batch[2].velocity];
    assert!(
        path.iter().any(|&piece| {
            if piece.project(point).0 > 1e-8 {
                return false;
            }
            let normal_velocity = match piece {
                Piece::Line(a, b) => {
                    ((b[0] - a[0]) * velocity[1] - (b[1] - a[1]) * velocity[0]) / piece.length()
                }
                Piece::Arc(center, radius, _) => {
                    ((point[0] - center[0]) * velocity[0] + (point[1] - center[1]) * velocity[1])
                        / radius
                }
            };
            normal_velocity.abs() < 1e-8
        }),
        "velocity {velocity:?} is not tangent at {point:?}"
    );
}

/**
 * Feed a reversal while moving, followed by another reversal and a stop.
 */
fn requests(exchange: u64) -> Stimulus {
    let demand = match exchange {
        0..1050 => 1.,
        1050..2700 => -1.,
        2700..3200 => 0.5,
        _ => 0.,
    };
    signal(exchange, demand)
}

/**
 * Supply a constant normalized advance request.
 */
fn forward(exchange: u64) -> Stimulus {
    signal(exchange, 1.)
}

/**
 * Bind normalized demand to independent advance and retract speed magnitudes.
 */
fn controlled(
    sample: &Sample,
    geometry: Geometry,
) -> impl crate::cycle::MotionExecution<Start = ()> + use<> {
    let scale = Scale::new(2., 1.5).unwrap();
    source(sample, geometry)
        .with_control(0, move |value, _| scale.velocity(value))
        .unwrap()
}

/**
 * Start once and verify both directions against the programmed geometry.
 */
#[test]
fn normalized_requests_retrace_each_geometry() {
    for geometry in [
        Geometry::Line,
        Geometry::Polyline,
        Geometry::Arc,
        Geometry::Circle,
        Geometry::Mixed,
    ] {
        let run = super::super::run_with_inputs(
            configuration(),
            4200,
            |sample| controlled(sample, geometry),
            |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
            requests,
        );
        assert_eq!(run.outcome, Ok(()), "{geometry:?}");
        assert!(!run.reports.iter().any(|r| r.state == Execution::Faulted));
        let path = pieces(geometry);
        let mut positions = Vec::with_capacity(run.commands.len());
        let mut previous = 0.;
        for command in &run.commands {
            check_tangent(&path, command);
            assert_eq!(command[0].position, super::super::INITIAL[0]);
            assert_eq!(command[0].velocity, 0.);
            let scalar = travel(&path, [command[1].position, command[2].position], previous);
            assert!(
                (scalar - previous).abs() <= 2. * configuration().cycle.as_secs_f64() + 1e-8,
                "{geometry:?}: discontinuous travel {previous} -> {scalar}"
            );
            assert!(command.iter().all(|axis| axis.velocity.is_finite()));
            positions.push(scalar);
            previous = scalar;
        }
        let peak = positions[1049];
        assert!(peak > 6., "{geometry:?}: insufficient advance {peak}");
        assert!(positions[1100] < positions[1050] + 1., "{geometry:?}");
        assert!(positions[1500] < peak - 0.1, "{geometry:?}: no reversal");
        assert!(
            positions[2699] < 1e-8,
            "{geometry:?}: failed to retrace to start"
        );
        assert!(positions[3100] > positions[2700] + 0.1, "{geometry:?}");
        assert!(
            (positions[4199] - positions[4000]).abs() < 1e-8,
            "{geometry:?}"
        );
        assert!(
            run.commands[4199][1..]
                .iter()
                .all(|axis| axis.velocity == 0.)
        );
    }
}

/**
 * Build a pair of collinear lines to check continuous passage at their join.
 */
fn collinear(sample: &Sample) -> impl crate::cycle::MotionExecution<Start = ()> + use<> {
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
    let bound = AxisKinematicLimit::new(Some(4.), Some(8.), Some(8.), Some(40.)).unwrap();
    let limits = AxisKinematicLimits::new(space.clone(), [bound; 2]).unwrap();
    let scale = Scale::new(2., 1.5).unwrap();
    ReactivePath::on_polyline(
        &axes,
        [
            line(point(-20., 11.), point(-20., 14.)),
            line(point(-20., 14.), point(-20., 17.)),
        ],
        &limits,
        configuration().cycle,
        sample,
        |owned| owned.indices().eq([1, 2]),
    )
    .unwrap()
    .with_control(0, move |value, _| scale.velocity(value))
    .unwrap()
}

/**
 * Verify compatible lines pass at speed while incompatible turns and arc
 * transitions stop, including when a reversal is requested around a join.
 */
#[test]
fn normalized_requests_obey_junction_stops() {
    let continuous = super::super::run_with_inputs(
        configuration(),
        900,
        collinear,
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        forward,
    );
    assert_eq!(continuous.outcome, Ok(()));
    assert!(
        continuous
            .commands
            .iter()
            .any(|batch| (batch[2].position - 14.).abs() < 0.01 && batch[2].velocity > 1.)
    );

    for (geometry, joins) in [
        (Geometry::Polyline, vec![3., 7.]),
        (Geometry::Mixed, vec![3., 3. + PI]),
    ] {
        let run = super::super::run_with_inputs(
            configuration(),
            2600,
            |sample| controlled(sample, geometry),
            |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
            forward,
        );
        assert_eq!(run.outcome, Ok(()), "{geometry:?}");
        let path = pieces(geometry);
        let mut previous = 0.;
        let mut stopped = vec![false; joins.len()];
        for batch in &run.commands {
            check_tangent(&path, batch);
            let scalar = travel(&path, [batch[1].position, batch[2].position], previous);
            for (index, &join) in joins.iter().enumerate() {
                if (scalar - join).abs() < 1e-8 && batch[1..].iter().all(|axis| axis.velocity == 0.)
                {
                    stopped[index] = true;
                }
            }
            previous = scalar;
        }
        assert!(
            stopped.iter().all(|&value| value),
            "{geometry:?}: {stopped:?}"
        );
    }
}

/**
 * Reverse just before and at the first stopped junction. The baseline locates
 * the exchange from actual commands rather than assuming a stopping time.
 */
#[test]
fn reverse_near_and_at_an_incompatible_join() {
    let baseline = super::super::run_with_inputs(
        configuration(),
        1400,
        |sample| controlled(sample, Geometry::Polyline),
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        forward,
    );
    assert_eq!(baseline.outcome, Ok(()));
    let junction = baseline
        .commands
        .iter()
        .position(|batch| {
            (batch[2].position - 14.).abs() < 1e-10
                && batch[1..].iter().all(|axis| axis.velocity == 0.)
        })
        .unwrap();
    for switch in [junction - 4, junction + 1] {
        let run = super::super::run_with_inputs(
            configuration(),
            2200,
            |sample| controlled(sample, Geometry::Polyline),
            |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
            move |exchange| signal(exchange, if exchange < switch as u64 { 1. } else { -1. }),
        );
        assert_eq!(run.outcome, Ok(()));
        assert!((run.commands[switch][2].position - 14.).abs() < 0.1);
        if switch == junction + 1 {
            assert!((run.commands[junction][2].position - 14.).abs() < 1e-10);
            assert!(
                run.commands[junction][1..]
                    .iter()
                    .all(|axis| axis.velocity == 0.)
            );
        }
        let path = pieces(Geometry::Polyline);
        let mut previous = 0.;
        let mut minimum_velocity = 0_f64;
        for batch in &run.commands {
            check_tangent(&path, batch);
            let scalar = travel(&path, [batch[1].position, batch[2].position], previous);
            assert!((scalar - previous).abs() <= 0.008 + 1e-8);
            minimum_velocity = minimum_velocity.min(batch[2].velocity);
            previous = scalar;
        }
        assert!(minimum_velocity < -0.5);
        assert!(previous.abs() < 1e-8);
        assert!(
            run.commands.last().unwrap()[1..]
                .iter()
                .all(|axis| axis.velocity == 0.)
        );
    }
}

/**
 * Traverse the complete programmed path in both directions.
 */
fn full_traversal(exchange: u64) -> Stimulus {
    signal(exchange, if exchange < 3500 { 1. } else { -1. })
}

/**
 * Retrace every element, including the complete circle without wrapping.
 */
#[test]
fn full_paths_retrace_to_the_original_start() {
    for geometry in [Geometry::Polyline, Geometry::Circle, Geometry::Mixed] {
        let run = super::super::run_with_inputs(
            configuration(),
            7500,
            |sample| controlled(sample, geometry),
            |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
            full_traversal,
        );
        assert_eq!(run.outcome, Ok(()), "{geometry:?}");
        let path = pieces(geometry);
        let length: f64 = path.iter().map(|piece| piece.length()).sum();
        let mut previous = 0.;
        let mut maximum = 0_f64;
        for batch in &run.commands {
            let scalar = travel(&path, [batch[1].position, batch[2].position], previous);
            assert!((scalar - previous).abs() <= 0.008 + 1e-8, "{geometry:?}");
            maximum = maximum.max(scalar);
            previous = scalar;
        }
        assert!(
            (maximum - length).abs() < 1e-8,
            "{geometry:?}: {maximum} / {length}"
        );
        assert!(previous.abs() < 1e-8, "{geometry:?}: {previous}");
        assert!(
            run.commands.last().unwrap()[1..]
                .iter()
                .all(|axis| axis.velocity == 0.)
        );
    }
}

/**
 * Verify signed normalized control on one axis while the other axes hold.
 */
#[test]
fn normalized_single_axis_reverses_and_stops() {
    let run = super::super::run_with_inputs(
        configuration(),
        4200,
        |sample| {
            let scale = Scale::new(2., 1.5).unwrap();
            super::super::Reactive::new(1, 3, configuration(), sample)
                .unwrap()
                .with_control(0, move |value, _| scale.velocity(value))
                .unwrap()
        },
        |tick, _, _| Ok((tick == 1).then_some(Action::Start(()))),
        requests,
    );
    assert_eq!(run.outcome, Ok(()));
    assert!(run.commands[1000][1].velocity > 0.);
    assert!(run.commands[1500][1].velocity < 0.);
    assert!(run.commands[3100][1].velocity > 0.);
    assert!(run.commands[4199][1].velocity == 0.);
    for batch in &run.commands {
        assert_eq!(batch[0].position, super::super::INITIAL[0]);
        assert_eq!(batch[2].position, super::super::INITIAL[2]);
    }
}
