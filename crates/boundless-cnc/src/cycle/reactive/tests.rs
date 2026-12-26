//! Run the real cyclic owner with a synchronous, bounded simulated bus.

mod arc;
mod arc_mapping;
mod arc_stress;
mod composite;
mod cyclic;
mod cyclic_geometry;
mod external;
mod faults;
mod geometric;
mod geometric_mapping;
mod geometric_stress;
mod motion;
mod partial;
mod partial_lifecycle;
mod path;
mod periodic;
mod periodic_lifecycle;
mod polyline;
mod polyline_stress;
mod sequence;
mod sequence_lifecycle;
mod timed;
mod timed_lifecycle;

use super::Reactive;
use crate::{
    Axis, Bus, CycleScheduler, DriveFault, DriveState, Feedback, Limits, SchedulingError,
    SchedulingStatus, Setpoint, ShutdownError,
    cycle::{Action, Owner, Report, drive},
};
use boundless_benchmark::measurement::allocations::{
    AllocationCounters, AllocationTracker, CountingAllocator,
};
use crossbeam_channel::{Sender, bounded};
use std::time::{Duration, Instant};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const INITIAL: [f64; 3] = [7., -20., 11.];

/**
 * The default path reserves every slot. A reactive source reserves only its
 * selected slot, even when every setpoint is stationary.
 */
#[test]
fn ownership_is_independent_of_command_values() {
    use crate::{
        AxisOwnership, AxisOwnershipError, MotionSource,
        cycle::{MotionExecution, Sample, path_clock::Clock},
    };

    let mut sample = Sample::default();
    for (index, position) in INITIAL.into_iter().enumerate() {
        sample.feedback[index].state = DriveState::Enabled;
        sample.feedback[index].position = position;
        sample.command[index].position = position;
    }
    let stationary = sample.command;
    let mut execution = Reactive::new(1, 3, limits(), &sample).unwrap();
    let other = Reactive::new(2, 3, limits(), &sample).unwrap();
    let selected = execution.axis_ownership(3).unwrap();
    assert!(selected.indices().eq([1]));
    assert_eq!(
        execution.axis_ownership(2),
        Err(AxisOwnershipError::AxisCountMismatch)
    );

    execution.apply(Action::Start(0.), &sample);
    execution.prepare(&mut sample, 3, limits().cycle);
    assert_eq!(sample.command, stationary);
    assert_eq!(execution.axis_ownership(3), Ok(selected));
    execution.apply(Action::Start(1.), &sample);
    execution.prepare(&mut sample, 3, limits().cycle);
    for (axis, &held) in stationary[..3].iter().enumerate() {
        assert_eq!(sample.command[axis] != held, selected.owns(axis));
    }
    assert_eq!(execution.axis_ownership(3), Ok(selected));

    let planned = Clock::new(AxisOwnership::all(3).unwrap())
        .axis_ownership(3)
        .unwrap();
    assert!(planned.indices().eq(0..3));
    assert_eq!(
        AxisOwnership::validate_disjoint(3, &[selected, other.axis_ownership(3).unwrap()]),
        Ok(())
    );
    assert_eq!(
        AxisOwnership::validate_disjoint(3, &[planned, selected]),
        Err(AxisOwnershipError::Overlap(1))
    );
}

/**
 * Nominal limits in axis units and seconds.
 */
fn limits() -> Limits {
    Limits {
        velocity: 4.,
        acceleration: 8.,
        jerk: 40.,
        cycle: Duration::from_millis(1),
    }
}

struct Run {
    outcome: Result<(), ShutdownError>,
    reports: Vec<Report>,
    commands: Vec<[Setpoint; 3]>,
}

struct SimulatedBus<I, F, P> {
    control: F,
    inputs: P,
    disconnect: usize,
    actions: Option<Sender<Action<I>>>,
    commands: Vec<[Setpoint; 3]>,
    finished: Sender<Vec<[Setpoint; 3]>>,
    tracker: Option<AllocationTracker>,
}

impl<I: Send + 'static, F, P> Bus for SimulatedBus<I, F, P>
where
    P: FnMut(u64) -> Stimulus + Send + 'static,
    F: FnMut(usize, &[Setpoint], &mut [Feedback]) -> Result<Option<Action<I>>, DriveFault>
        + Send
        + 'static,
{
    /**
     * Report stationary measured positions distinct from configured defaults.
     */
    fn initialize(
        &mut self,
        _: &[Axis],
        _: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        for (drive, position) in feedback.iter_mut().zip(INITIAL) {
            drive.position = position;
            drive.state = DriveState::Enabled;
        }
        Ok(())
    }

    /**
     * Mirror the command, then allow the test to model a delay or failure
     * and enqueue one request for the next evaluation.
     */
    fn layout(&self) -> crate::ProcessLayout {
        crate::ProcessLayout {
            inputs: crate::Channels {
                numeric: 3,
                ..Default::default()
            },
            ..Default::default()
        }
    }

    /** Exchange a precomputed test stimulus alongside the drive batch. */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        _: &crate::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut crate::ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.tracker.get_or_insert_with(AllocationTracker::start);
        self.commands.push(commands.try_into().unwrap());
        for (drive, command) in feedback.iter_mut().zip(commands) {
            drive.position = command.position;
            drive.velocity = command.velocity;
        }
        let tick = self.commands.len();
        if let Some(action) = (self.control)(tick, commands, feedback)? {
            self.actions.as_ref().unwrap().try_send(action).unwrap();
        }
        if tick == self.disconnect {
            let tracker = self.tracker.take().unwrap();
            let before = tracker.snapshot().counters;
            drop(tracker);
            assert_eq!(before, AllocationCounters::default());
            // Simulate the external owner dropping its sender. This happens
            // off the cyclic thread in production.
            self.actions = None;
            self.tracker = Some(AllocationTracker::start());
        }
        (self.inputs)(inputs.exchange()).write(inputs);
        Ok(())
    }

    /**
     * Check the entire cyclic interval before reclaiming channels or traces.
     */
    fn shutdown(&mut self) {
        let tracker = self.tracker.take().unwrap();
        let counters = tracker.snapshot().counters;
        drop(tracker);
        assert_eq!(counters, AllocationCounters::default());
        self.finished
            .try_send(std::mem::take(&mut self.commands))
            .unwrap();
    }
}

struct LogicalTicks(usize);

impl CycleScheduler for LogicalTicks {
    /**
     * No platform scheduling is needed.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "test",
            fallback: None,
        })
    }

    /**
     * Bound a failed stop even if the worker never becomes inactive.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        self.0 = self
            .0
            .checked_sub(1)
            .ok_or(SchedulingError::Backend("cycle limit"))?;
        Ok(())
    }
}

/**
 * Reserve all channel and trace storage before entering the worker. Allow
 * additional exchanges to finish a controlled stop after disconnection.
 */
fn run(
    limits: Limits,
    cycles: usize,
    control: impl FnMut(usize, &[Setpoint], &mut [Feedback]) -> Result<Option<Action<f64>>, DriveFault>
    + Send
    + 'static,
) -> Run {
    run_execution(
        limits,
        cycles,
        |sample| Reactive::new(1, 3, limits, sample).unwrap(),
        control,
    )
}

/**
 * Exercise the same worker, simulated drives and heap checks for any execution.
 */
fn run_execution<E: crate::cycle::MotionExecution>(
    limits: Limits,
    cycles: usize,
    setup: impl FnOnce(&crate::cycle::Sample) -> E,
    control: impl FnMut(
        usize,
        &[Setpoint],
        &mut [Feedback],
    ) -> Result<Option<Action<E::Start>>, DriveFault>
    + Send
    + 'static,
) -> Run
where
    E::Start: Send + 'static,
{
    run_with_inputs(limits, cycles, setup, control, Stimulus::new)
}

/**
 * Supply one deterministic process image per hardware exchange.
 */
fn run_with_inputs<E: crate::cycle::MotionExecution>(
    limits: Limits,
    cycles: usize,
    setup: impl FnOnce(&crate::cycle::Sample) -> E,
    control: impl FnMut(
        usize,
        &[Setpoint],
        &mut [Feedback],
    ) -> Result<Option<Action<E::Start>>, DriveFault>
    + Send
    + 'static,
    inputs: impl FnMut(u64) -> Stimulus + Send + 'static,
) -> Run
where
    E::Start: Send + 'static,
{
    let capacity = cycles + 3000;
    let (actions, incoming) = bounded(1);
    let (reports, received) = bounded(capacity + 1);
    let (finished, trace) = bounded(1);
    let mut bus = Owner(SimulatedBus {
        control,
        inputs,
        disconnect: cycles,
        actions: Some(actions),
        commands: Vec::with_capacity(capacity),
        finished,
        tracker: None,
    });
    let axes = ["Z", "X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let sample = bus.initialize(&axes, limits.cycle).unwrap();
    let execution = setup(&sample);
    let outcome = drive::<false, _>(
        bus,
        sample,
        axes.len(),
        limits.cycle,
        execution,
        incoming,
        reports,
        None,
        LogicalTicks(capacity),
        |_| {},
    );
    Run {
        outcome,
        reports: received.try_iter().collect(),
        commands: trace.try_recv().unwrap(),
    }
}

/**
 * Reject mismatched axes, invalid motion limits and nonstationary batches
 * before running the first tick. Preserve unused command slots.
 */
#[test]
fn stationary_initialization_and_configuration() {
    use crate::{
        Execution,
        cycle::{MotionExecution, Sample},
    };
    let mut sample = Sample::default();
    for drive in &mut sample.feedback[..3] {
        drive.state = DriveState::Enabled;
    }
    let valid = sample.clone();
    for (axis, count) in [(0, 0), (3, 3), (0, sample.command.len() + 1)] {
        assert!(Reactive::new(axis, count, limits(), &sample).is_err());
    }
    for configuration in [
        Limits {
            velocity: f64::INFINITY,
            ..limits()
        },
        Limits {
            acceleration: 0.,
            ..limits()
        },
        Limits {
            jerk: -1.,
            ..limits()
        },
        Limits {
            cycle: Duration::ZERO,
            ..limits()
        },
    ] {
        assert!(Reactive::new(1, 3, configuration, &sample).is_err());
    }
    for invalid in [0, 1, 2, 3, 4] {
        sample = valid.clone();
        match invalid {
            0 => sample.feedback[1].velocity = 0.1,
            1 => sample.feedback[2].state = DriveState::Disabled,
            2 => sample.command[0].position = f64::NAN,
            3 => sample.command[1].velocity = 0.1,
            _ => sample.feedback[1].position = 0.5,
        }
        assert!(Reactive::new(1, 3, limits(), &sample).is_err());
    }
    sample = valid.clone();
    let mut execution = Reactive::new(1, 3, limits(), &sample).unwrap();
    sample.command[3].position = 123.;
    execution.apply(Action::Start(1.), &sample);
    execution.prepare(&mut sample, 3, limits().cycle);
    assert_eq!(sample.command[3].position, 123.);
    let original = sample.command;
    execution.prepare(&mut sample, 3, Duration::from_millis(2));
    assert_eq!(
        execution.status(),
        (Execution::Faulted, Some("CYCLE_PERIOD"))
    );
    assert_eq!(original, sample.command);
}

/** Test scenarios drive channel zero, with an optional decoy or third channel. */
struct Stimulus {
    exchange: u64,
    numeric: [Option<f64>; 3],
}
impl Stimulus {
    /** Prepare a missing observation without heap traffic. */
    fn new(exchange: u64) -> Self {
        Self {
            exchange,
            numeric: [None; 3],
        }
    }
    /** Preserve acquisition identity on every scripted channel. */
    fn write(self, inputs: &mut crate::ProcessInputs) {
        for (index, value) in self.numeric.into_iter().enumerate() {
            if let Some(value) = value {
                inputs
                    .set_numeric(
                        index,
                        boundless_hal::Sample::tagged(self.exchange, inputs.exchange(), value),
                    )
                    .unwrap();
            }
        }
    }
}
/** Script a demand for the first numeric channel. */
fn signal(exchange: u64, demand: f64) -> Stimulus {
    let mut stimulus = Stimulus::new(exchange);
    stimulus.numeric[0] = Some(demand);
    stimulus
}
/** Allocate the test machine image before starting a source. */
fn machine_sample() -> crate::cycle::Sample {
    crate::cycle::Sample {
        inputs: crate::ProcessInputs::new(crate::Channels {
            numeric: 3,
            ..Default::default()
        })
        .unwrap(),
        ..Default::default()
    }
}
