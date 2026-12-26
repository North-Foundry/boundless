//! Two-axis dogleg through the real worker, optionally paired with a third drive.

use crate::{
    Axis, Bus, Composite, CycleScheduler, CycleTiming, DriveFault, DriveState, Feedback, Limits,
    Setpoint,
    cycle::{
        Action, MotionExecution, Owner, Sample, drive,
        reactive::{Reactive, ReactivePath},
    },
};
use boundless_runtime::{AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath};
use crossbeam_channel::{Sender, bounded};
use std::time::Duration;

pub const LIMITS: Limits = Limits {
    velocity: 1.,
    acceleration: 100.,
    jerk: 10_000.,
    cycle: Duration::from_millis(1),
};
pub const CORNER: f64 = 0.04037;
pub const REVERSE: usize = 95;
pub const END: usize = 130;

/**
 * Build a fresh source on X and Y. Z remains available to the peer.
 */
fn source(axes: &[Axis], sample: &Sample) -> ReactivePath {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let points = [[0., 0.], [CORNER, 0.], [CORNER, 0.2]];
    let lines = points.windows(2).map(|p| {
        LinearPath::new(space.position(p[0]).unwrap(), space.position(p[1]).unwrap()).unwrap()
    });
    let bound = AxisKinematicLimit::new(
        Some(LIMITS.velocity),
        Some(LIMITS.acceleration),
        None,
        Some(LIMITS.jerk),
    )
    .unwrap();
    let bounds = AxisKinematicLimits::new(space.clone(), [bound; 2]).unwrap();
    ReactivePath::on_polyline(axes, lines, &bounds, LIMITS.cycle, sample, |owned| {
        owned.indices().eq([0, 1])
    })
    .unwrap()
}

/**
 * Resolve the phase indices outside timing with the same prepared commands.
 * Each index denotes preparation, one exchange before the setpoint is sent.
 */
pub fn phases() -> [usize; 4] {
    let mut sample = Sample::default();
    for drive in &mut sample.feedback[..3] {
        drive.state = DriveState::Enabled;
    }
    let mut path = source(&axes(), &sample);
    path.apply(Action::Start(1.), &sample);
    let mut phases = [31, 0, 0, 0];
    for tick in 1..=END {
        if tick == REVERSE {
            path.apply(Action::Start(-1.), &sample);
        }
        let [x, y, ..] = sample.command;
        path.prepare(&mut sample, 3, LIMITS.cycle);
        let [next_x, next_y, ..] = sample.command;
        if tick == 31 {
            assert_eq!(next_x.velocity, 1.);
        }
        if x.velocity == 1. && next_x.velocity < 1. {
            phases[1] = tick;
        }
        if y.velocity == 0. && next_y.velocity > 0. {
            assert_eq!(path.active_segment(), 1);
            assert_eq!((x.position, x.velocity), (CORNER, 0.));
            phases[2] = tick;
        }
        if y.velocity >= 0. && next_y.velocity < 0. {
            phases[3] = tick;
        }
    }
    assert!(phases.windows(2).all(|p| p[0] < p[1]));
    assert!(phases[2] < REVERSE && phases[3] > REVERSE);
    phases
}

/**
 * Use identical machine order for the two configurations.
 */
fn axes() -> [Axis; 3] {
    ["X", "Y", "Z"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    })
}

struct Mirror<I> {
    sender: Option<Sender<Action<I>>>,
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
     * Echo exchanged commands and inject one signed update via the worker channel.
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
    assert_eq!(report.sample.command[0].position, CORNER);
    assert!(report.sample.command[1].velocity < 0.);
}

/**
 * Dispatch once outside the measured worker window.
 */
pub fn trial(composed: bool, scheduler: impl CycleScheduler, observe: impl FnMut(CycleTiming)) {
    let mut initial = Sample::default();
    for drive in &mut initial.feedback[..3] {
        drive.state = DriveState::Enabled;
    }
    let path = source(&axes(), &initial);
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
            scheduler,
            observe,
        );
    } else {
        run(path, 1., -1., scheduler, observe);
    }
}
