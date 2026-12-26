//! Public controller fixture with a suspended logical consumer.
use boundless_benchmark::measurement::{
    allocations::{AllocationCounters, AllocationTracker, measure_operation_snapshot},
    sampling::{duration_ns, measure_once_ns},
};
use boundless_cnc::*;
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, MotionOperation, TraversalPath,
    hal::Sample,
};
use boundless_sim::VirtualBus;
use crossbeam_channel::{Sender, bounded};
use std::{
    cell::Cell,
    thread,
    time::{Duration, Instant},
};

pub const PAIRS: usize = 4;
pub const WINDOW: usize = 32;

fn machine() -> Configuration {
    Configuration {
        id: "stream".into(),
        axes: ["X", "Y"]
            .map(|id| Axis {
                id: id.into(),
                initial: 0.,
            })
            .into(),
        limits: Limits {
            velocity: 20.,
            acceleration: 200.,
            jerk: 2000.,
            cycle: Duration::from_millis(10),
        },
    }
}

fn program(pairs: usize) -> impl ExactSizeIterator<Item = MotionOperation> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let limit = AxisKinematicLimit::new(Some(5.), Some(50.), Some(50.), Some(500.)).unwrap();
    let limits = AxisKinematicLimits::new(axes.clone(), [limit; 2]).unwrap();
    (0..2 * pairs).map(move |entry| {
        let index = entry / 2;
        let start = 10. + 2. * index as f64;
        if entry % 2 == 0 {
            return MotionOperation::Planned(format!("G90 G01 X{start} Y0 F120"));
        }
        let path = LinearPath::new(
            axes.position([start, 0.]).unwrap(),
            axes.position([start + 1., 0.]).unwrap(),
        )
        .unwrap();
        MotionOperation::Reactive {
            path: TraversalPath::Line(path),
            limits: limits.clone(),
            channel: 0,
            max_advance_velocity: 2.,
            max_retract_velocity: 2.,
        }
    })
}

thread_local! {
 static POSITION:Cell<f64>=const {Cell::new(0.)};
}

struct Drives {
    inner: VirtualBus,
    tracker: Option<AllocationTracker>,
    counts: Sender<AllocationCounters>,
}

impl Bus for Drives {
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.inner.initialize(axes, cycle, feedback)
    }
    fn layout(&self) -> ProcessLayout {
        self.inner.layout()
    }
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        self.tracker.get_or_insert_with(AllocationTracker::start);
        self.inner.exchange(commands, outputs, feedback, inputs)?;
        POSITION.set(commands[0].position);
        inputs.set_numeric(0, Sample::Value(1.))?;
        Ok(())
    }
    fn shutdown(&mut self) {
        if let Some(tracker) = self.tracker.take() {
            let counts = tracker.snapshot().counters;
            drop(tracker);
            self.counts.try_send(counts).unwrap();
        }
        self.inner.shutdown();
    }
}

struct Scheduler {
    paused: bool,
}

thread_local! {
 static RESUME:Cell<Option<Instant>>=const {Cell::new(None)};
}

impl CycleScheduler for Scheduler {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "mixed_stream",
            fallback: None,
        })
    }
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        if !self.paused && POSITION.get() >= 1. {
            self.paused = true;
            thread::sleep(Duration::from_millis(10));

            RESUME.set(Some(Instant::now()));
        } else {
            thread::sleep(Duration::from_micros(20));
        }
        Ok(())
    }
}

#[derive(Default)]
pub struct Trace {
    pub ticks: Vec<f64>,
    pub windows: Vec<f64>,
    pub transitions: Vec<f64>,
    pub recovery: f64,
    pub production: f64,
    pub build: f64,
    pub worker: AllocationCounters,
}

pub fn execute(pairs: usize, run: bool) -> (Trace, u64) {
    let (send, receive) = bounded(16384);
    let (counts, heap) = bounded(1);
    let bus = Drives {
        inner: VirtualBus::default().with_layout(ProcessLayout {
            inputs: Channels {
                numeric: 4,
                ..Default::default()
            },
            ..Default::default()
        }),
        tracker: None,
        counts,
    };
    let mut trace = Trace::default();
    let mut controller = None;
    let (_, memory) = measure_operation_snapshot(|| {
        let mut entries = Vec::new();
        trace.production = measure_once_ns(|| entries = program(pairs).collect()) as f64;
        let motion = MotionConfig::operations(entries, |_| true);
        let builder = Controller::builder(machine(), bus, motion)
            .dialect(|names| {
                boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard)
            })
            .scheduler(Scheduler { paused: false })
            .cycle_timing(move |cycle| {
                let position = POSITION.get();
                if position > 0. && position < 9. + 2. * pairs as f64 - 1e-8 {
                    send.try_send((position, cycle, RESUME.take())).unwrap();
                }
            });
        trace.build = measure_once_ns(|| controller = Some(builder.build().unwrap())) as f64;
    });
    let cnc = controller.unwrap();
    if run {
        cnc.start().unwrap();
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            if let Some(status) = cnc.operation_status() {
                assert_ne!(status.overall, Execution::Faulted, "{status:?}");
                if status.overall == Execution::Completed {
                    assert_eq!(status.index, 2 * pairs - 1);
                    break;
                }
            }
            assert!(Instant::now() < deadline, "mixed stream timeout");
            thread::sleep(Duration::from_micros(100));
        }
    }
    cnc.try_shutdown().unwrap();
    if run {
        trace.worker = heap.try_recv().unwrap();
        let mut boundary = 10.;
        let mut released = None;
        let mut previous = 0.;
        for (position, cycle, resume) in receive.try_iter() {
            let cost = duration_ns(cycle.finished - cycle.woke) as f64;
            trace.ticks.push(cost);
            if let Some(start) = resume {
                released = Some(start);
            }
            if position > previous {
                if let Some(start) = released.take() {
                    trace.recovery = duration_ns(cycle.finished - start) as f64;
                }
                previous = position;
            }
            if (position - boundary).abs() < 1e-8 {
                trace.transitions.push(cost);
            } else if position > boundary {
                boundary += 1.;
            }
        }
        assert!(trace.transitions.len() >= 2 * pairs - 1);
        assert!(trace.recovery > 0. && boundary == 9. + 2. * pairs as f64);
        trace.windows = trace
            .ticks
            .as_chunks::<WINDOW>()
            .0
            .iter()
            .map(|window| window.iter().sum::<f64>() / WINDOW as f64)
            .collect();
    }
    (trace, memory.peak_bytes)
}
