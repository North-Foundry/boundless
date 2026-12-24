//! Matched external and cyclic requests through the actual CNC worker.

use crate::{
    Axis, Bus, Composite, CycleContext, CycleScheduler, CycleTiming, DriveFault, DriveState,
    Execution, Feedback, ProcessInputs, Setpoint,
    cycle::{
        Action, MotionExecution, Owner, Sample, drive,
        reactive::{Reactive, ReactivePath},
    },
    reactive_circular_path_workload::{END, LIMITS, RETRACT, REVERSE, axes},
    reactive_geometric_path_workload::{geometry, source},
};
use crossbeam_channel::{Sender, bounded};
use std::time::Duration;

#[derive(Clone, Copy, Debug)]
pub enum Scenario {
    Mono,
    Mixed,
    Composite,
}

impl Scenario {
    /**
     * Return the stable metric prefix.
     */
    pub fn name(self) -> &'static str {
        match self {
            Self::Mono => "mono",
            Self::Mixed => "mixed",
            Self::Composite => "composite",
        }
    }
}

/**
 * Demonstration law used by both the worker and the isolated measurement.
 */
fn controller(value: f64, _: CycleContext<'_>) -> Result<f64, &'static str> {
    Ok(value * 0.5)
}

/**
 * Tag each process image with its actual exchange and match the external trace.
 */
fn inputs(exchange: u64) -> ProcessInputs {
    let mut image = ProcessInputs::new(exchange);
    image.numeric[0] = Some(if exchange < RETRACT as u64 || exchange >= REVERSE as u64 {
        2.
    } else {
        -2.
    });
    image
}

struct Mirror<I> {
    sender: Option<Sender<Action<I>>>,
    retract: Option<I>,
    reverse: Option<I>,
    tick: usize,
}

impl<I: Send + 'static> Bus for Mirror<I> {
    /**
     * Enable stationary drives.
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
     * Echo one command batch.
     */
    fn cycle(
        &mut self,
        commands: &[Setpoint],
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.tick += 1;
        for (drive, command) in feedback.iter_mut().zip(commands) {
            drive.position = command.position;
            drive.velocity = command.velocity;
        }
        if self.tick == RETRACT
            && let Some(input) = self.retract.take()
        {
            self.sender
                .as_ref()
                .unwrap()
                .try_send(Action::Start(input))
                .unwrap();
        }
        if self.tick == REVERSE
            && let Some(input) = self.reverse.take()
        {
            self.sender
                .as_ref()
                .unwrap()
                .try_send(Action::Start(input))
                .unwrap();
        }
        if self.tick == END + 1 {
            self.sender = None;
        }
        Ok(())
    }

    /**
     * Return process inputs in the same exchange as the drive feedback.
     */
    fn cycle_with_inputs(
        &mut self,
        commands: &[Setpoint],
        feedback: &mut [Feedback],
        exchange: u64,
    ) -> Result<ProcessInputs, DriveFault> {
        self.cycle(commands, feedback)?;
        Ok(inputs(exchange))
    }

    /**
     * The mirror has no physical resources.
     */
    fn shutdown(&mut self) {}
}

/**
 * Run one bounded worker trial, excluding setup from wake-to-preparation timing.
 */
fn run<E: MotionExecution>(
    execution: E,
    start: E::Start,
    retract: Option<E::Start>,
    reverse: Option<E::Start>,
    scheduler: impl CycleScheduler,
    observe: impl FnMut(CycleTiming),
) where
    E::Start: Send + 'static,
{
    let (sender, actions) = bounded(1);
    sender.try_send(Action::Start(start)).unwrap();
    let mut bus = Owner(Mirror {
        sender: Some(sender),
        retract,
        reverse,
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
        scheduler,
        observe,
    )
    .unwrap();
    let report = trace
        .try_iter()
        .find(|r| r.sample.cycles == END as u64)
        .unwrap();
    assert_eq!(report.state, Execution::Running);
    assert!(
        report.sample.command[..3]
            .iter()
            .all(|point| point.velocity.is_finite())
    );
    assert_eq!(report.sample.command[1].velocity, 0.);
}

/**
 * Construct matched sources before driving the worker.
 */
pub fn trial(
    scenario: Scenario,
    cyclic: bool,
    scheduler: impl CycleScheduler,
    observe: impl FnMut(CycleTiming),
) {
    let mut sample = Sample::default();
    for drive in &mut sample.feedback[..3] {
        drive.state = DriveState::Enabled;
    }
    match (scenario, cyclic) {
        (Scenario::Mono, false) => run(
            Reactive::new(0, 3, LIMITS, &sample).unwrap(),
            1.,
            Some(-1.),
            Some(1.),
            scheduler,
            observe,
        ),
        (Scenario::Mono, true) => run(
            Reactive::new(0, 3, LIMITS, &sample)
                .unwrap()
                .with_control(0, controller)
                .unwrap(),
            (),
            None,
            None,
            scheduler,
            observe,
        ),
        (Scenario::Mixed, false) => run(
            source(ELEMENTS, &axes(), &sample),
            1.,
            Some(-1.),
            Some(1.),
            scheduler,
            observe,
        ),
        (Scenario::Mixed, true) => run(
            source(ELEMENTS, &axes(), &sample)
                .with_control(0, controller)
                .unwrap(),
            (),
            None,
            None,
            scheduler,
            observe,
        ),
        (Scenario::Composite, false) => {
            let pair = Composite::new(
                source(ELEMENTS, &axes(), &sample),
                Reactive::new(2, 3, LIMITS, &sample).unwrap(),
                &sample.command[..3],
                |a, b| a.indices().eq([0, 1]) && b.indices().eq([2]),
            )
            .unwrap();
            run(
                pair,
                (Some(1.), Some(0.5)),
                Some((Some(-1.), None)),
                Some((Some(1.), None)),
                scheduler,
                observe,
            );
        }
        (Scenario::Composite, true) => {
            let path: ReactivePath = source(ELEMENTS, &axes(), &sample);
            let pair = Composite::new(
                path.with_control(0, controller).unwrap(),
                Reactive::new(2, 3, LIMITS, &sample).unwrap(),
                &sample.command[..3],
                |a, b| a.indices().eq([0, 1]) && b.indices().eq([2]),
            )
            .unwrap();
            run(pair, (Some(()), Some(0.5)), None, None, scheduler, observe);
        }
    }
}

/**
 * Hold a steady process image for the isolated law.
 */
pub struct ControllerFixture(Sample);

/**
 * Prepare valid feedback before the timed batch.
 */
pub fn controller_fixture() -> ControllerFixture {
    let mut sample = Sample {
        inputs: inputs(1),
        ..Sample::default()
    };
    for drive in &mut sample.feedback[..3] {
        drive.state = DriveState::Enabled;
    }
    ControllerFixture(sample)
}

/**
 * Invoke the same law without motion or worker overhead.
 */
pub fn control_tick(fixture: &ControllerFixture) {
    use std::hint::black_box;
    let context = CycleContext {
        period: LIMITS.cycle,
        feedback: &fixture.0.feedback[..3],
        inputs: &fixture.0.inputs,
        state: Execution::Running,
    };
    black_box(
        controller(
            black_box(fixture.0.inputs.numeric[0].unwrap()),
            black_box(context),
        )
        .unwrap(),
    );
}

pub const PRIME: usize = 25;
pub const ELEMENTS: usize = 10;

/**
 * Prepare the same cruise state before each isolated measurement.
 */
pub fn math_fixture(scenario: Scenario) -> MathFixture {
    let mut fixture = match scenario {
        Scenario::Mono => MathFixture::Mono(LIMITS.online_motion(0.).unwrap()),
        Scenario::Mixed | Scenario::Composite => {
            let (parts, limits) = geometry(ELEMENTS);
            MathFixture::Mixed(
                boundless_runtime::ReactiveGeometricPath::new(parts, &limits).unwrap(),
            )
        }
    };
    for _ in 0..PRIME {
        math_tick(&mut fixture);
    }
    let state = match &fixture {
        MathFixture::Mono(tracker) => tracker.state(),
        MathFixture::Mixed(tracker) => tracker.state(),
    };
    assert!((state.velocity - 1.).abs() < 1e-12 && state.acceleration == 0.);
    fixture
}

pub enum MathFixture {
    Mono(boundless_runtime::OnlineMotion),
    Mixed(boundless_runtime::ReactiveGeometricPath),
}

/**
 * Advance the scalar mathematical source, including its geometric projection.
 */
pub fn math_tick(fixture: &mut MathFixture) {
    match fixture {
        MathFixture::Mono(tracker) => {
            std::hint::black_box(
                tracker
                    .tick(std::hint::black_box(1.), LIMITS.cycle)
                    .unwrap(),
            );
        }
        MathFixture::Mixed(tracker) => {
            std::hint::black_box(
                tracker
                    .tick(std::hint::black_box(1.), LIMITS.cycle)
                    .unwrap(),
            );
        }
    }
}
