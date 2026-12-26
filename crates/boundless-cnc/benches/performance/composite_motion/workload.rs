//! Fixed virtual machine used only by the external composite benchmark.

use crate::{
    Axis, AxisOwnership, Bus, Composite, CycleScheduler, CycleTiming, DriveFault, DriveState,
    Execution, Feedback, Limits, Setpoint,
    cycle::{Action, MotionExecution, Owner, Sample, drive, path_clock::Clock, reactive::Reactive},
    machine::MAX_AXES,
    producer::Stream,
    ramp::{Ramp, ramp_width},
};
use crossbeam_channel::{Sender, bounded};
use std::time::Duration;

pub const LIMITS: Limits = Limits {
    velocity: 4.,
    acceleration: 20.,
    jerk: 200.,
    cycle: Duration::from_millis(1),
};
pub const PRELUDE: usize = 300;
pub const WINDOW: usize = 240;
const TARGET: f64 = 3.;
const END: usize = PRELUDE + WINDOW;

/**
 * Prepare compact buffered positions for the same constant-feed segment
 * in every planned case. Keep the endpoint beyond the shutdown ramp.
 */
fn stream(ownership: AxisOwnership) -> Stream {
    let width = ramp_width(LIMITS).unwrap();
    let length = END + 2 * width + 8;
    let (writer, points) = bounded(length);
    for tick in 1..=length {
        let mut point = [0.; MAX_AXES];
        point[0] = tick as f64 * 0.001;
        writer.try_send(point).unwrap();
    }
    let (done, terminal) = bounded(1);
    done.try_send(Ok(())).unwrap();
    Stream {
        ownership,
        points,
        terminal,
        ramp: Ramp::new(width),
    }
}

struct Mirror<I> {
    sender: Option<Sender<Action<I>>>,
    transition: Option<Action<I>>,
    tick: usize,
    process: bool,
}

impl<I: Send + 'static> Bus for Mirror<I> {
    /**
     * Start two enabled drives at their zero references.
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
     * Echo both commands. Apply the phase change on the first measured
     * preparation and disconnect just outside the measurement window.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        _: &crate::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut crate::ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.tick += 1;
        for (drive, point) in feedback.iter_mut().zip(commands) {
            drive.position = point.position;
            drive.velocity = point.velocity;
        }
        if self.tick == PRELUDE + 1
            && let Some(action) = self.transition.take()
        {
            self.sender.as_ref().unwrap().try_send(action).unwrap();
        }
        if self.tick == END + 1 {
            self.sender = None;
        }
        if self.process {
            inputs.set_numeric(0, boundless_hal::Sample::Value(TARGET))?;
        }
        Ok(())
    }

    /**
     * Reserve the demand channel before the first exchange.
     */
    fn layout(&self) -> crate::ProcessLayout {
        crate::ProcessLayout {
            inputs: crate::Channels {
                numeric: usize::from(self.process),
                ..Default::default()
            },
            ..Default::default()
        }
    }

    /**
     * No physical outputs are attached.
     */
    fn shutdown(&mut self) {}
}

/**
 * Execute the real worker. Inspect the preallocated report queue after
 * teardown to verify that the observed interval covered the intended phase.
 */
fn run<E: MotionExecution>(
    variant: &str,
    execution: E,
    start: E::Start,
    transition: Option<Action<E::Start>>,
    mut scheduler: impl CycleScheduler,
    observe: impl FnMut(CycleTiming),
) where
    E::Start: Send + 'static,
{
    let (sender, actions) = bounded(1);
    sender.try_send(Action::Start(start)).unwrap();
    let mut bus = Owner(Mirror {
        sender: Some(sender),
        transition,
        tick: 0,
        process: variant == "process",
    });
    let axes = ["X", "Y"].map(|id| Axis {
        id: id.into(),
        initial: 0.,
    });
    let sample = bus.initialize(&axes, LIMITS.cycle).unwrap();
    let (reports, trace) = bounded(256);
    scheduler.prepare(LIMITS.cycle).unwrap();
    drive::<true, _>(
        bus,
        sample,
        2,
        LIMITS.cycle,
        execution,
        actions,
        reports,
        None,
        scheduler,
        observe,
    )
    .unwrap();
    let mut checked = 0;
    for report in trace.try_iter() {
        assert_eq!(report.sample.underruns, 0);
        let tick = report.sample.cycles as usize;
        if tick == PRELUDE || tick == END {
            let [planned, reactive, ..] = report.sample.command;
            let braking = variant == "braking" && tick == END;
            assert_eq!(
                report.state,
                if braking {
                    Execution::Stopping
                } else {
                    Execution::Running
                }
            );
            if matches!(variant, "reactive" | "streaming" | "process") {
                assert_eq!(planned, Setpoint::default());
            } else if braking {
                assert!(planned.velocity > 0. && planned.velocity < 1.);
            } else {
                assert!((planned.velocity - 1.).abs() < 1e-9);
            }
            match variant {
                "planned" => assert_eq!(reactive, Setpoint::default()),
                "reversal" if tick == END => assert!(reactive.velocity < 0.),
                _ if braking => assert!(reactive.velocity > 0. && reactive.velocity < TARGET),
                _ => assert!((reactive.velocity - TARGET).abs() < 1e-9),
            }
            checked += 1;
        }
    }
    assert_eq!(checked, 2);
}

/**
 * Dispatch once before entering a statically specialized worker. The caller
 * supplies the scheduling policy and the existing cycle timing observer.
 */
pub fn trial(variant: &str, scheduler: impl CycleScheduler, observe: impl FnMut(CycleTiming)) {
    let mut initial = Sample {
        inputs: crate::external_control_workload::image(),
        ..Default::default()
    };
    for drive in &mut initial.feedback[..2] {
        drive.state = DriveState::Enabled;
    }
    let ownership = AxisOwnership::new(2, &[0]).unwrap();
    let clock = Clock::new(ownership);
    let mut reactive = Reactive::new(1, 2, LIMITS, &initial).unwrap();
    match variant {
        "planned" => run(variant, clock, stream(ownership), None, scheduler, observe),
        "process" => {
            reactive.connect(Some(0));
            run(variant, reactive, 0., None, scheduler, observe);
        }
        "streaming" => {
            // Simulate the external writer after each timed interval. Start
            // from rest so cruise verifies consumption of the streamed input.
            let mailbox = reactive.connect(None).unwrap();
            let mut publisher = None;
            let mut tick = 0;
            let mut observe = observe;
            run(variant, reactive, 0., None, scheduler, |timing| {
                observe(timing);
                tick += 1;
                if tick < END {
                    publisher
                        .get_or_insert_with(|| mailbox.open(1).unwrap())
                        .publish(TARGET)
                        .unwrap();
                }
            });
        }
        "reactive" => run(variant, reactive, TARGET, None, scheduler, observe),
        _ => {
            let pair = Composite::new(clock, reactive, &initial.command[..2], |_, _| true).unwrap();
            let transition = match variant {
                "composite" => None,
                "reversal" => Some(Action::Start((None, Some(-TARGET)))),
                "braking" => Some(Action::Stop),
                _ => panic!("unknown workload"),
            };
            run(
                variant,
                pair,
                (Some(stream(ownership)), Some(TARGET)),
                transition,
                scheduler,
                observe,
            );
        }
    }
}
