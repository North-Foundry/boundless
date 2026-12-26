//! Comparable line, polyline, and circular worker scenarios.

use crate::{
    Axis, Bus, Composite, CycleScheduler, CycleTiming, DriveFault, DriveState, Feedback, Limits,
    Setpoint,
    cycle::{
        Action, MotionExecution, Owner, Sample, drive,
        reactive::{Reactive, ReactivePath},
    },
};
use boundless_runtime::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath,
};
use crossbeam_channel::{Sender, bounded};
use std::time::Duration;

pub const LIMITS: Limits = Limits {
    velocity: 1.,
    acceleration: 100.,
    jerk: 10_000.,
    cycle: Duration::from_millis(1),
};
pub const LENGTH: f64 = 0.2;
pub const RETRACT: usize = 270;
pub const REVERSE: usize = 350;
pub const END: usize = 520;
const RADIUS: f64 = LENGTH / std::f64::consts::TAU;

/**
 * Place the start at machine zero with the center on positive X.
 */
fn circle() -> (CircularArc, AxisKinematicLimits) {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let center = space.position([RADIUS, 0.]).unwrap();
    let arc = CircularArc::new(
        center,
        [0, 1],
        RADIUS,
        std::f64::consts::PI,
        std::f64::consts::TAU,
    )
    .unwrap();
    let limit = AxisKinematicLimit::new(
        Some(LIMITS.velocity),
        Some(LIMITS.acceleration),
        None,
        Some(LIMITS.jerk),
    )
    .unwrap();
    (arc, AxisKinematicLimits::new(space, [limit; 2]).unwrap())
}

/**
 * Use the exact core envelope for the axis-aligned comparison paths.
 */
pub fn effective_limits() -> AxisKinematicLimit {
    let (arc, physical) = circle();
    boundless_runtime::ReactiveCircularPath::new(arc, &physical)
        .unwrap()
        .limits()
}

#[derive(Clone, Copy, Debug)]
pub enum Geometry {
    Line,
    Polyline,
    Arc,
}

/**
 * Bind the same two drives and preserve equal scalar travel and limits.
 */
fn source(geometry: Geometry, axes: &[Axis], sample: &Sample) -> ReactivePath {
    let (arc, physical) = circle();
    let space = physical.axis_space();
    let bounds = AxisKinematicLimits::new(space.clone(), [effective_limits(); 2]).unwrap();
    let compatible = |owned: crate::AxisOwnership| owned.indices().eq([0, 1]);
    match geometry {
        Geometry::Arc => {
            ReactivePath::on_arc(axes, arc, &physical, LIMITS.cycle, sample, compatible).unwrap()
        }
        Geometry::Line => {
            let path = LinearPath::new(
                space.position([0., 0.]).unwrap(),
                space.position([LENGTH, 0.]).unwrap(),
            )
            .unwrap();
            ReactivePath::on_line(axes, path, &bounds, LIMITS.cycle, sample, compatible).unwrap()
        }
        Geometry::Polyline => {
            let point = |x, y| space.position([x, y]).unwrap();
            let parts = [
                LinearPath::new(point(0., 0.), point(LENGTH / 2., 0.)).unwrap(),
                LinearPath::new(point(LENGTH / 2., 0.), point(LENGTH, 0.)).unwrap(),
            ];
            ReactivePath::on_polyline(axes, parts, &bounds, LIMITS.cycle, sample, compatible)
                .unwrap()
        }
    }
}

/**
 * Resolve exact preparation ticks outside timed trials from projected
 * signed speeds and scalar endpoint status. Ignore trigonometric roundoff.
 */
pub fn phases(geometry: Geometry) -> [usize; 6] {
    use crate::cycle::reactive::PathStatus;
    let mut sample = Sample::default();
    for drive in &mut sample.feedback[..3] {
        drive.state = DriveState::Enabled;
    }
    let mut path = source(geometry, &axes(), &sample);
    let mut indices = [5, 50, 0, 0, 250, 0];
    let mut previous = 0.;
    let cap = effective_limits().max_velocity().unwrap();
    for tick in 1..=END {
        match tick {
            1 | REVERSE => path.apply(Action::Start(1.), &sample),
            RETRACT => path.apply(Action::Start(-1.), &sample),
            _ => {}
        }
        path.prepare(&mut sample, 3, LIMITS.cycle);
        let [x, y, ..] = sample.command;
        let speed = match geometry {
            Geometry::Arc => {
                ((x.position - RADIUS) * y.velocity - y.position * x.velocity) / RADIUS
            }
            _ => x.velocity,
        };
        if tick == indices[0] {
            assert!(speed > previous && speed < cap);
        }
        if tick == indices[1] {
            assert!((speed - cap).abs() < 1e-12);
        }
        if tick < RETRACT && previous >= cap - 1e-12 && speed < cap - 1e-12 {
            indices[2] = tick;
        }
        if previous > 0. && path.path_status() == PathStatus::Final && tick < RETRACT {
            indices[3] = tick;
        }
        if tick == indices[4] || tick == END {
            assert_eq!(
                path.path_status(),
                PathStatus::Final,
                "{geometry:?} at {tick} speed {speed} {x:?} {y:?}"
            );
        }
        if tick == REVERSE {
            assert!(previous < 0.);
        }
        if tick > REVERSE && previous <= 0. && speed > 0. {
            indices[5] = tick;
        }
        previous = speed;
    }
    assert!(indices.windows(2).all(|pair| pair[0] < pair[1]));
    indices
}

/**
 * Use identical machine order for the two configurations.
 */
pub(crate) fn axes() -> [Axis; 3] {
    ["X", "Y", "Z"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    })
}

struct Mirror<I> {
    sender: Option<Sender<Action<I>>>,
    retract: Option<Action<I>>,
    reverse: Option<Action<I>>,
    tick: usize,
}

impl<I: Send + 'static> Bus for Mirror<I> {
    /**
     * Start all axes at rest.
     */
    fn initialize(
        &mut self,
        _: &[Axis],
        _: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        for drive in feedback {
            drive.state = DriveState::Enabled;
        }
        Ok(())
    }

    /**
     * Echo exchanged commands and inject signed updates via the worker channel.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        _: &crate::ProcessOutputs,
        feedback: &mut [Feedback],
        _: &mut crate::ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.tick += 1;
        for (drive, point) in feedback.iter_mut().zip(commands) {
            drive.position = point.position;
            drive.velocity = point.velocity;
        }
        if self.tick == RETRACT {
            self.sender
                .as_ref()
                .unwrap()
                .try_send(self.retract.take().unwrap())
                .unwrap();
        }
        if self.tick == REVERSE {
            self.sender
                .as_ref()
                .unwrap()
                .try_send(self.reverse.take().unwrap())
                .unwrap();
        }
        if self.tick == END + 1 {
            self.sender = None;
        }
        Ok(())
    }

    /**
     * The virtual drives need no shutdown operation.
     */
    fn shutdown(&mut self) {}
}

/**
 * Execute the same bounded exchange sequence for either source type.
 */
fn run<E: MotionExecution>(
    execution: E,
    start: E::Start,
    retract: E::Start,
    reverse: E::Start,
    scheduler: impl CycleScheduler,
    observe: impl FnMut(CycleTiming),
) where
    E::Start: Send + 'static,
{
    let (sender, actions) = bounded(1);
    sender.try_send(Action::Start(start)).unwrap();
    let mut bus = Owner(Mirror {
        sender: Some(sender),
        retract: Some(Action::Start(retract)),
        reverse: Some(Action::Start(reverse)),
        tick: 0,
    });
    let sample = bus.initialize(&axes(), LIMITS.cycle).unwrap();
    let (reports, trace) = bounded(64);
    drive::<true, _>(
        bus,
        sample,
        3,
        LIMITS.cycle,
        execution,
        actions,
        reports,
        None,
        scheduler,
        observe,
    )
    .unwrap();
    let report = trace
        .try_iter()
        .find(|r| r.sample.cycles == END as u64)
        .unwrap();
    assert_eq!(report.state, crate::Execution::Running);
    assert_eq!(report.sample.command[0].velocity, 0.);
    assert_eq!(report.sample.command[1].velocity, 0.);
}

/**
 * Dispatch once outside the measured worker window.
 */
pub fn trial(
    geometry: Geometry,
    composed: bool,
    scheduler: impl CycleScheduler,
    observe: impl FnMut(CycleTiming),
) {
    run_path(
        |axes, initial| source(geometry, axes, initial),
        composed,
        scheduler,
        observe,
    );
}

/**
 * Use the same bus, commands and optional peer for all XY worker benchmarks.
 */
pub(crate) fn run_path(
    build: impl FnOnce(&[Axis], &Sample) -> ReactivePath,
    composed: bool,
    scheduler: impl CycleScheduler,
    observe: impl FnMut(CycleTiming),
) {
    let mut initial = Sample::default();
    for drive in &mut initial.feedback[..3] {
        drive.state = DriveState::Enabled;
    }
    let path = build(&axes(), &initial);
    if composed {
        let peer = Reactive::new(2, 3, LIMITS, &initial).unwrap();
        let pair = Composite::new(path, peer, &initial.command[..3], |a, b| {
            a.indices().eq([0, 1]) && b.indices().eq([2])
        })
        .unwrap();
        run(
            pair,
            (Some(1.), Some(0.5)),
            (Some(-1.), None),
            (Some(1.), None),
            scheduler,
            observe,
        );
    } else {
        run(path, 1., -1., 1., scheduler, observe);
    }
}

/**
 * Check that the scalar phases coincide across all compared geometries.
 */
#[test]
fn matched_worker_phases() {
    let arc = phases(Geometry::Arc);
    assert_eq!(phases(Geometry::Line), arc);
    assert_eq!(phases(Geometry::Polyline), arc);
}
