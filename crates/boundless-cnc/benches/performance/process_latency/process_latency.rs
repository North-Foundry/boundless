//! Measure the operational handoff and macro wakeup through the real CNC worker.

extern crate boundless_runtime;
extern crate boundless_sdk;
extern crate boundless_sim;
extern crate boundless_standard;

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{AllocationSnapshot, AllocationTracker, CountingAllocator},
        sample_adaptive_average_ns,
        sampling::duration_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricSummary, MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_cnc::{
    Axis, Bus, Configuration, Controller, CycleScheduler, DriveFault, Execution, Feedback, Limits,
    MotionConfig, ProcessInputs, ProcessLayout, ProcessOutputs, SchedulingError, SchedulingStatus,
    Setpoint,
    process_timing::{self, Event},
};
use boundless_runtime::{InstructionContext, Runtime};
use boundless_sdk::{
    MotionOperation,
    executable::{
        ExecutableInstruction, ExecutionContext, ExecutionError, InstructionCompletion,
        PlanningPolicy,
    },
    gcode::{Arguments, Instruction, InstructionDefinition, InstructionError, SchemaError},
    hal::{ChannelLayout, Sample},
    process::ProcessMapping,
    state::{Access, Component, Error as StateError, StateDefinition, StateLifetime, WriteHandle},
};
use boundless_sim::VirtualBus;
use boundless_standard::dialects::standard;
use std::{
    collections::BTreeMap,
    future::{Future, poll_fn},
    sync::{
        OnceLock,
        atomic::{
            AtomicBool, AtomicI64, AtomicU64, AtomicUsize,
            Ordering::{Acquire, Relaxed, Release},
        },
        mpsc::{Receiver, SyncSender, sync_channel},
    },
    thread,
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const OUTPUT: &str = "/benchmark/output";
const OTHER: &str = "/benchmark/independent";
const INPUT: &str = "/benchmark/input";
const SOURCE: &str = "G90\nG01 X0.05 F600\nM42\nG01 X0.1 F600";
const PERIODS_US: [u64; 5] = [250, 500, 1000, 2000, 4000];
const REPORTS_US: [u64; 2] = [10_000, 40_000];
const UPDATES: i64 = 16;
const WINDOW: usize = 32;
const GATE_WARMUP: u64 = 4;
const BURST: i64 = 1024;
const TIMEOUT: Duration = Duration::from_secs(10);
const CAPACITY: usize = 262_144;

// A fresh trial reuses fixed storage. Every callback reserves one unique slot;
// the reader visits the slots only after the CNC has joined all its threads.
// This also avoids introducing a mutex or channel into the observed worker.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u64)]
enum Kind {
    Request = 1,
    Accepted,
    Acquired,
    Acknowledged,
    Resumed,
    InputRequest,
    InputAvailable,
    InputResumed,
    Cutoff,
    Exchange,
    Tick,
    BusDuration,
}

#[derive(Default)]
struct Slot {
    kind: AtomicU64,
    timestamp: AtomicU64,
    a: AtomicU64,
    b: AtomicU64,
    c: AtomicU64,
}

#[derive(Clone, Copy)]
struct Row {
    kind: u64,
    timestamp: u64,
    a: u64,
    b: u64,
    c: u64,
}

static EPOCH: OnceLock<Instant> = OnceLock::new();
static SLOTS: OnceLock<Box<[Slot]>> = OnceLock::new();
static NEXT: AtomicUsize = AtomicUsize::new(0);
static INPUT_REQUESTED: AtomicI64 = AtomicI64::new(0);
static DONE: AtomicBool = AtomicBool::new(false);

fn now() -> u64 {
    duration_ns(EPOCH.get().expect("benchmark clock").elapsed()).max(1)
}

fn push(kind: Kind, a: u64, b: u64, c: u64) {
    push_at(kind, now(), a, b, c);
}

fn push_at(kind: Kind, timestamp: u64, a: u64, b: u64, c: u64) {
    let index = NEXT.fetch_add(1, Relaxed);
    let slot = &SLOTS.get().expect("benchmark storage")[index];
    slot.kind.store(kind as u64, Relaxed);
    slot.timestamp.store(timestamp, Relaxed);
    slot.a.store(a, Relaxed);
    slot.b.store(b, Relaxed);
    slot.c.store(c, Relaxed);
}

fn observe(event: Event) {
    match event {
        Event::Accepted { version } => push(Kind::Accepted, version, 0, 0),
        Event::Acquired { version, exchange } => push(Kind::Acquired, version, exchange, 0),
        Event::Acknowledged { version } => push(Kind::Acknowledged, version, 0, 0),
        Event::InputCommitStart { exchange, at } => push_at(
            Kind::InputAvailable,
            duration_ns(at.duration_since(*EPOCH.get().expect("benchmark clock"))),
            exchange,
            0,
            0,
        ),
        Event::Cutoff { exchange } => push(Kind::Cutoff, exchange, 0, 0),
    }
}

fn initialize() {
    EPOCH.get_or_init(Instant::now);
    SLOTS.get_or_init(|| (0..CAPACITY).map(|_| Slot::default()).collect());
    process_timing::set_observer(observe).expect("benchmark observer");
}

fn reset(period_us: u64, report_us: u64) {
    NEXT.store(0, Relaxed);
    INPUT_REQUESTED.store(0, Relaxed);
    DONE.store(false, Relaxed);
    process_timing::set_reporting_cadence(report_us.div_ceil(period_us));
}

fn collect() -> Vec<Row> {
    let mut rows: Vec<_> = SLOTS.get().unwrap()[..NEXT.load(Relaxed)]
        .iter()
        .map(|slot| Row {
            kind: slot.kind.load(Relaxed),
            timestamp: slot.timestamp.load(Relaxed),
            a: slot.a.load(Relaxed),
            b: slot.b.load(Relaxed),
            c: slot.c.load(Relaxed),
        })
        .collect();
    rows.sort_by_key(|row| row.timestamp);
    rows
}

struct Handler(InstructionDefinition);

impl Instruction<InstructionContext> for Handler {
    fn definition(&self) -> &InstructionDefinition {
        &self.0
    }
    fn executable(&self) -> bool {
        true
    }
    fn declare_states(&self, component: &mut Component) {
        component.require_write::<i64>(OUTPUT);
        component.require_read::<i64>(INPUT);
    }
    fn execute(&self, _: &Arguments, ctx: &mut InstructionContext) -> Result<(), InstructionError> {
        ctx.defer(Task)
    }
}

struct Task;

impl ExecutableInstruction for Task {
    fn planning(&self) -> PlanningPolicy {
        PlanningPolicy::Continue
    }
    async fn execute(self, ctx: ExecutionContext) -> Result<InstructionCompletion, ExecutionError> {
        for value in 1..=UPDATES {
            push(Kind::Request, value as u64, 0, 0);
            ctx.write_transmitted(OUTPUT, value).await?;
            push(Kind::Resumed, value as u64, 0, 0);
        }
        for value in 1..=UPDATES {
            // Arm the device only once the wait has actually been polled
            // and is pending. The device samples on its next exchange.
            let mut wait = std::pin::pin!(ctx.wait_until::<i64>(INPUT, |input| input == value));
            let mut armed = false;
            poll_fn(|cx| {
                let result = wait.as_mut().poll(cx);
                if !armed && result.is_pending() {
                    push(Kind::InputRequest, value as u64, 0, 0);
                    INPUT_REQUESTED.store(value, Release);
                    armed = true;
                }
                result
            })
            .await?;
            assert!(armed, "input wait did not suspend");
            push(Kind::InputResumed, value as u64, 0, 0);
        }
        DONE.store(true, Release);
        ctx.complete()
    }
}

struct Drives(VirtualBus);

impl Bus for Drives {
    fn channel_layout(&self) -> Option<&ChannelLayout> {
        self.0.channel_layout()
    }
    fn initialize(
        &mut self,
        axes: &[Axis],
        cycle: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        self.0.initialize(axes, cycle, feedback)
    }
    fn layout(&self) -> ProcessLayout {
        self.0.layout()
    }
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        outputs: &ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut ProcessInputs,
    ) -> Result<(), DriveFault> {
        let start = Instant::now();
        self.0.exchange(commands, outputs, feedback, inputs)?;
        let duration = duration_ns(start.elapsed());
        let Sample::Value(input) = inputs.integer(0)? else {
            unreachable!("virtual input always valid")
        };
        push(
            Kind::Exchange,
            inputs.exchange(),
            outputs.integer(0)? as u64,
            input as u64,
        );
        push(
            Kind::BusDuration,
            duration,
            outputs.integer(1)? as u64,
            inputs.exchange(),
        );
        Ok(())
    }
    fn shutdown(&mut self) {
        self.0.shutdown();
    }
}

struct Fixture {
    runtime: Runtime,
    mapping: ProcessMapping,
    bus: Drives,
    output: WriteHandle<i64>,
    other: WriteHandle<i64>,
}

fn fixture() -> Fixture {
    let names = ["X".into()];
    let mut setup = Runtime::builder(&names, |axes| -> Result<_, SchemaError> {
        standard(axes)?
            .into_builder()
            .instruction(Handler(InstructionDefinition::builder("M42").build()?))
            .build()
    })
    .unwrap();
    setup.allow_write("M42", OUTPUT).unwrap();
    setup.allow_read("M42", INPUT).unwrap();
    let owner = setup.authority();
    let mut component = Component::default();
    for path in [OUTPUT, OTHER] {
        component.declare(
            StateDefinition::new(path, 0_i64)
                .lifetime(StateLifetime::Runtime)
                .allow_read(&owner)
                .allow_write(&owner)
                .external_access(Access::ReadOnly),
        );
        component.require_read_write::<i64>(path);
    }
    component.declare(
        StateDefinition::<i64>::uninitialized(INPUT)
            .lifetime(StateLifetime::ProcessInput)
            .allow_read(&owner)
            .allow_write(&owner)
            .external_access(Access::WriteOnly),
    );
    component.require_write::<i64>(INPUT);
    let id = setup.add_component(&owner, component);
    let runtime = setup.link().unwrap();
    let bindings = runtime.bindings(id).unwrap().clone();
    let output = bindings.write::<i64>(OUTPUT).unwrap();
    let other = bindings.write::<i64>(OTHER).unwrap();
    let mut channels = ProcessLayout::builder();
    let requested = channels.output::<i64>("output").unwrap();
    let independent = channels.output::<i64>("independent").unwrap();
    let input = channels.input::<i64>("input").unwrap();
    let mapping = ProcessMapping::builder(runtime.registry(), bindings)
        .output(OUTPUT, requested)
        .output(OTHER, independent)
        .input(INPUT, input)
        .build()
        .unwrap();
    let bus = VirtualBus::default()
        .with_channels(channels.build().unwrap())
        .with_device(move |_, image| {
            input.set(image, Sample::Value(INPUT_REQUESTED.load(Acquire)))
        });
    Fixture {
        runtime,
        mapping,
        bus: Drives(bus),
        output,
        other,
    }
}

fn config(period_us: u64) -> Configuration {
    Configuration {
        id: "process-latency".into(),
        axes: vec![Axis {
            id: "X".into(),
            initial: 0.,
        }],
        limits: Limits {
            velocity: 20.,
            acceleration: 200.,
            jerk: 2000.,
            cycle: Duration::from_micros(period_us),
        },
    }
}

fn trial(period: u64, report: u64, heap: bool) -> (Vec<Row>, Option<(AllocationSnapshot, u64)>) {
    reset(period, report);
    let Fixture {
        runtime,
        mapping,
        bus,
        ..
    } = fixture();
    let (send, receive) = sync_channel(1);
    let mut tracker = None;
    let mut measured = false;
    let mut tracked_cycles = 0;
    let motion = MotionConfig::operations(vec![MotionOperation::Planned(SOURCE.into())], |_| true)
        .queue_capacity(1);
    let cnc = Controller::builder(config(period), bus, motion)
        .dialect(move |_| Ok(runtime))
        .process_mapping(mapping)
        .cycle_timing(move |cycle| {
            push(
                Kind::Tick,
                duration_ns(cycle.finished - cycle.woke),
                duration_ns(cycle.woke.saturating_duration_since(cycle.deadline)),
                0,
            );
            if heap && !measured {
                if tracker.is_none() {
                    tracker = Some(AllocationTracker::start());
                } else {
                    tracked_cycles += 1;
                }
                if DONE.load(Acquire) {
                    let snapshot = tracker.take().unwrap().snapshot();
                    send.try_send((snapshot, tracked_cycles)).unwrap();
                    measured = true;
                }
            }
        })
        .build()
        .unwrap();
    cnc.start().unwrap();
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if let Some(status) = cnc.operation_status() {
            assert_ne!(status.overall, Execution::Faulted, "{status:?}");
            if status.overall == Execution::Completed {
                break;
            }
        }
        assert!(Instant::now() < deadline, "process latency trial timed out");
        thread::sleep(Duration::from_micros(100));
    }
    cnc.try_shutdown().unwrap();
    let snapshot = heap.then(|| {
        receive
            .try_recv()
            .expect("missing worker allocation observation")
    });
    (collect(), snapshot)
}

// A deterministic scheduler holds the real worker at a cycle boundary while
// the synchronous producer attempts a fixed burst. On sender disconnection it
// returns to paced scheduling so unwinding or shutdown can complete.
struct Gate {
    waiting: SyncSender<()>,
    permits: Receiver<()>,
}

impl CycleScheduler for Gate {
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "benchmark-gated",
            fallback: None,
        })
    }
    fn wait_until(&mut self, deadline: Instant) -> Result<(), SchedulingError> {
        if self.waiting.try_send(()).is_ok() {
            match self.permits.recv_timeout(TIMEOUT) {
                Ok(()) => return Ok(()),
                Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                    return Err(SchedulingError::Backend("benchmark gate timed out"));
                }
                Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => (),
            }
        }
        thread::sleep(deadline.saturating_duration_since(Instant::now()));
        Ok(())
    }
}

struct Saturation {
    accepted: u64,
    busy: u64,
    independent: u64,
    recovery: u64,
    accepted_memory: AllocationSnapshot,
    rejected_memory: AllocationSnapshot,
    rejected_midpoint_bytes: i64,
}

fn saturation(period: u64, report: u64) -> Saturation {
    reset(period, report);
    let Fixture {
        runtime,
        mapping,
        bus,
        output,
        other,
    } = fixture();
    let (permit, permits) = sync_channel(1);
    let (waiting, boundary) = sync_channel(1);
    let cnc = Controller::builder(config(period), bus, MotionConfig::default())
        .dialect(move |_| Ok(runtime))
        .process_mapping(mapping)
        .scheduler(Gate { waiting, permits })
        .build()
        .unwrap();
    // These are dropped before the controller on unwind. Holding the gate
    // only affects this deterministic trial, never the latency measurements.
    let permit = permit;
    let boundary = boundary;
    boundary.recv_timeout(TIMEOUT).unwrap();
    let step = || {
        permit.send(()).unwrap();
        boundary.recv_timeout(TIMEOUT).unwrap();
    };
    for _ in 0..GATE_WARMUP {
        step();
    }
    let tracker = AllocationTracker::start();
    output.write(1).expect("first pending output");
    let accepted_memory = tracker.snapshot();
    let baseline = tracker.mark_baseline();
    let mut rejected_midpoint_bytes = 0;
    for value in 2..=BURST {
        assert!(
            matches!(output.write(value), Err(StateError::OutputBusy)),
            "saturated output must reject update {value}"
        );
        if value == BURST / 2 {
            rejected_midpoint_bytes = tracker.snapshot_since(&baseline).current_bytes;
        }
    }
    let rejected_memory = tracker.snapshot_since(&baseline);
    drop(tracker);
    other
        .write(1)
        .expect("independent output must remain writable");
    for _ in 0..4 {
        step();
    }
    let deadline = Instant::now() + TIMEOUT;
    loop {
        match output.write(BURST + 1) {
            Ok(()) => break,
            Err(StateError::OutputBusy) if Instant::now() < deadline => {
                thread::sleep(Duration::from_micros(100))
            }
            Err(error) => panic!("handoff failed to recover: {error}"),
        }
    }
    for _ in 0..4 {
        step();
    }
    drop(permit);
    drop(boundary);
    cnc.try_shutdown().unwrap();
    let rows = collect();
    let mut transmitted: Vec<_> = rows
        .iter()
        .filter(|row| row.kind == Kind::Exchange as u64)
        .map(|row| row.b as i64)
        .collect();
    transmitted.dedup();
    assert_eq!(transmitted.first(), Some(&0));
    assert_eq!(
        transmitted,
        [0, 1, BURST + 1],
        "accepted updates lost, reordered or superseded"
    );
    let first = rows_of(&rows, Kind::Exchange)
        .find(|row| row.b == 1)
        .unwrap();
    assert_eq!(first.a, GATE_WARMUP + 1, "missed first eligible exchange");
    let independent = rows_of(&rows, Kind::BusDuration)
        .find(|row| row.b == 1)
        .unwrap();
    assert_eq!(
        independent.c, first.a,
        "independent output missed first eligible exchange"
    );
    let recovered = rows_of(&rows, Kind::Exchange)
        .find(|row| row.b == (BURST + 1) as u64)
        .unwrap();
    assert_eq!(
        recovered.a,
        GATE_WARMUP + 5,
        "recovered output missed first eligible exchange"
    );
    Saturation {
        accepted: 1,
        busy: (BURST - 1) as u64,
        independent: 1,
        recovery: 1,
        accepted_memory,
        rejected_memory,
        rejected_midpoint_bytes,
    }
}

#[derive(Default)]
struct Samples {
    values: BTreeMap<&'static str, Vec<f64>>,
}

impl Samples {
    fn add(&mut self, name: &'static str, value: f64) {
        self.values.entry(name).or_default().push(value);
    }
    fn phase(
        &mut self,
        name: &'static str,
        cycles: &'static str,
        start: u64,
        end: u64,
        exchanges: &[u64],
    ) {
        assert!(
            start != 0 && end >= start,
            "{name}: invalid timestamps {start}..{end}"
        );
        self.add(name, (end - start) as f64);
        let count = exchanges.partition_point(|time| *time <= end)
            - exchanges.partition_point(|time| *time <= start);
        self.add(cycles, count as f64);
    }
    fn extend(&mut self, other: Self) {
        for (name, values) in other.values {
            self.values.entry(name).or_default().extend(values);
        }
    }
}

fn rows_of(rows: &[Row], kind: Kind) -> impl Iterator<Item = &Row> {
    rows.iter().filter(move |row| row.kind == kind as u64)
}

fn analyze(rows: &[Row]) -> Samples {
    let exchanges: Vec<_> = rows_of(rows, Kind::Exchange).collect();
    let times: Vec<_> = exchanges.iter().map(|row| row.timestamp).collect();
    let exchange_by_id: BTreeMap<_, _> = exchanges.iter().map(|row| (row.a, *row)).collect();
    let requests: Vec<_> = rows_of(rows, Kind::Request).collect();
    let resumed: Vec<_> = rows_of(rows, Kind::Resumed).collect();
    assert_eq!(requests.len(), UPDATES as usize);
    assert_eq!(resumed.len(), requests.len());
    let mut result = Samples::default();
    let mut previous = None;
    let mut previous_exchange = 0;
    let mut previous_hal = None;
    for (request, resume) in requests.into_iter().zip(resumed) {
        assert_eq!(request.a, resume.a);
        let accepted: Vec<_> = rows_of(rows, Kind::Accepted)
            .filter(|row| row.timestamp >= request.timestamp && row.timestamp <= resume.timestamp)
            .collect();
        assert_eq!(
            accepted.len(),
            1,
            "one accepted version required for write {}",
            request.a
        );
        let accepted = accepted[0];
        let acquired = rows_of(rows, Kind::Acquired)
            .find(|row| row.a == accepted.a)
            .expect("accepted version never acquired");
        let acknowledged = rows_of(rows, Kind::Acknowledged)
            .find(|row| row.a == accepted.a)
            .expect("accepted version never acknowledged");
        let hal = exchange_by_id[&acquired.b];
        assert_eq!(
            hal.b, request.a,
            "acquired version must transmit exact value"
        );
        assert!(
            hal.a > previous_exchange,
            "sequential updates must use distinct transfers"
        );
        previous_exchange = hal.a;
        let eligible = rows_of(rows, Kind::Cutoff)
            .find(|row| row.timestamp >= accepted.timestamp)
            .expect("no acquisition cutoff after accepted write");
        let cutoff = rows_of(rows, Kind::Cutoff)
            .find(|row| row.a == acquired.b)
            .expect("no cutoff for acquired transfer");
        // A producer can publish between the cutoff probe and the actual
        // acquisition check. Count such boundary races explicitly instead of
        // classifying them as negative scheduling delays.
        result.add(
            "acquired_before_next_cutoff_probe_count",
            f64::from(acquired.b < eligible.a),
        );
        result.add(
            "extra_acquisition_cycles",
            acquired.b.saturating_sub(eligible.a) as f64,
        );
        let first_cutoff = if acquired.b < eligible.a {
            // Publication raced within the probed boundary. The observed
            // acquisition establishes that it was eligible immediately.
            accepted.timestamp
        } else {
            eligible.timestamp
        };
        result.phase(
            "acceptance_to_cutoff",
            "acceptance_to_cutoff_cycles",
            accepted.timestamp,
            first_cutoff,
            &times,
        );
        result.phase(
            "eligible_cutoff_to_acquisition",
            "eligible_cutoff_to_acquisition_cycles",
            first_cutoff,
            acquired.timestamp,
            &times,
        );
        assert!(cutoff.timestamp <= acquired.timestamp);
        for (phase, cycles, start, end) in [
            (
                "request_to_acceptance",
                "request_to_acceptance_cycles",
                request.timestamp,
                accepted.timestamp,
            ),
            (
                "acceptance_to_acquisition",
                "acceptance_to_acquisition_cycles",
                accepted.timestamp,
                acquired.timestamp,
            ),
            (
                "acquisition_to_hal",
                "acquisition_to_hal_cycles",
                acquired.timestamp,
                hal.timestamp,
            ),
            (
                "hal_to_acknowledgement",
                "hal_to_acknowledgement_cycles",
                hal.timestamp,
                acknowledged.timestamp,
            ),
            (
                "acknowledgement_to_macro",
                "acknowledgement_to_macro_cycles",
                acknowledged.timestamp,
                resume.timestamp,
            ),
            (
                "write_to_hal_exchange",
                "write_to_hal_exchange_cycles",
                request.timestamp,
                hal.timestamp,
            ),
            (
                "hal_to_synchronization",
                "hal_to_synchronization_cycles",
                hal.timestamp,
                resume.timestamp,
            ),
        ] {
            result.phase(phase, cycles, start, end, &times);
        }
        if let Some(previous) = previous {
            result.phase(
                "confirmed_write_interval",
                "confirmed_write_interval_cycles",
                previous,
                resume.timestamp,
                &times,
            );
        }
        if let Some(previous) = previous {
            result.phase(
                "macro_to_next_write",
                "macro_to_next_write_cycles",
                previous,
                request.timestamp,
                &times,
            );
        }
        if let Some(previous) = previous_hal {
            result.phase(
                "hal_write_interval",
                "hal_write_interval_cycles",
                previous,
                hal.timestamp,
                &times,
            );
        }
        previous = Some(resume.timestamp);
        previous_hal = Some(hal.timestamp);
    }
    let inputs: Vec<_> = rows_of(rows, Kind::InputRequest).collect();
    let wakes: Vec<_> = rows_of(rows, Kind::InputResumed).collect();
    assert_eq!(inputs.len(), UPDATES as usize);
    assert_eq!(wakes.len(), inputs.len());
    for (request, resume) in inputs.into_iter().zip(wakes) {
        assert_eq!(request.a, resume.a);
        let hal = exchanges
            .iter()
            .find(|row| row.c == request.a)
            .expect("device input absent");
        let available = rows_of(rows, Kind::InputAvailable)
            .find(|row| {
                exchange_by_id
                    .get(&row.a)
                    .is_some_and(|exchange| exchange.c == request.a)
            })
            .expect("device input never became available");
        for (phase, cycles, start, end) in [
            (
                "input_request_to_hal",
                "input_request_to_hal_cycles",
                request.timestamp,
                hal.timestamp,
            ),
            (
                "hal_input_to_commit_start",
                "hal_input_to_commit_start_cycles",
                hal.timestamp,
                available.timestamp,
            ),
            (
                "hal_input_to_macro",
                "hal_input_to_macro_cycles",
                hal.timestamp,
                resume.timestamp,
            ),
            (
                "input_commit_start_to_macro",
                "input_commit_start_to_macro_cycles",
                available.timestamp,
                resume.timestamp,
            ),
        ] {
            result.phase(phase, cycles, start, end, &times);
        }
    }
    let ticks: Vec<_> = rows_of(rows, Kind::Tick).map(|row| row.a as f64).collect();
    assert!(ticks.len() >= WINDOW, "insufficient complete worker window");
    for window in ticks.as_chunks::<WINDOW>().0 {
        result.add(
            "worker_window_mean",
            MetricSummary::from_samples(window, MetricAggregation::Mean)
                .unwrap()
                .mean,
        );
    }
    for tick in ticks {
        result.add("worker_tick", tick);
    }
    for tick in rows_of(rows, Kind::Tick) {
        result.add("worker_wake_lateness", tick.b as f64);
    }
    for pair in times.windows(2) {
        result.add("hal_exchange_interval", (pair[1] - pair[0]) as f64);
    }
    for transfer in rows_of(rows, Kind::BusDuration) {
        result.add("virtual_bus_exchange", transfer.a as f64);
    }
    result
}

struct Benchmark;

impl ExternalBenchmark for Benchmark {
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:process_latency".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![
                MetricMode::Latency,
                MetricMode::Allocations,
                MetricMode::Memory,
            ],
        }
    }
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        match measure(request) {
            Ok(metrics) => {
                ExternalResult::passed(&self.identity(), metrics).expect("valid metrics")
            }
            Err(error) => ExternalResult::failed(&self.identity(), error),
        }
    }
}

fn define(
    request: &ExternalRequest,
    plan: &SamplingPlan,
    period: u64,
    report: u64,
    mode: MetricMode,
    name: &str,
    unit: MetricUnit,
) -> Result<MetricDefinition, String> {
    let timing = mode == MetricMode::Latency;
    let comparison = MetricComparability::new(
        &request.benchmark_id,
        request.benchmark_version,
        request.implementation_version,
        MEASUREMENT_METHODOLOGY_VERSION,
        mode,
        if timing {
            MetricAggregation::Median
        } else {
            MetricAggregation::Single
        },
    )
    .with_parameter("source", SOURCE)
    .with_parameter("period_us", period.to_string())
    .with_parameter("report_period_requested_us", report.to_string())
    .with_parameter("report_period_cycles", report.div_ceil(period).to_string())
    .with_parameter("output_updates", UPDATES.to_string())
    .with_parameter("input_updates", UPDATES.to_string())
    .with_parameter("window_cycles", WINDOW.to_string())
    .with_parameter("queue_capacity", "1")
    .with_parameter("burst_attempts", BURST.to_string())
    .with_parameter("warmup", plan.warmup_operations.to_string())
    .with_parameter("iterations", plan.iterations.to_string())
    .with_parameter("min_samples", plan.min_samples.to_string())
    .with_parameter("max_samples", plan.max_samples.to_string())
    .with_parameter("budget_ns", plan.budget.as_nanos().to_string())
    .with_parameter(
        "relative_sample_error",
        plan.relative_sample_error.to_string(),
    )
    .with_parameter(
        "probes",
        "process-timing, fixed atomic event records, virtual bus",
    )
    .with_parameter("cycle_counts", "successful HAL returns in (start,end]")
    .with_parameter(
        "input_availability_probe",
        "timestamp immediately before the atomic registry commit; lower bound on availability",
    );
    let direction = if matches!(
        name,
        "burst_accepted"
            | "burst_independent"
            | "burst_recovery"
            | "burst_busy"
            | "acquired_before_next_cutoff_probe_count"
            | "worker_tracked_cycle_count"
    ) || name.ends_with("_retained")
    {
        MetricDirection::Neutral
    } else {
        MetricDirection::LowerIsBetter
    };
    MetricDefinition::new(
        format!("p{period}_r{report}_{name}_{}", mode.as_str()),
        format!("{period} us HAL / {report} us reporting: {name}"),
        unit,
        direction,
        if timing {
            MetricTolerance::default_timing()
        } else {
            MetricTolerance::exact()
        },
        if timing {
            comparison
        } else {
            comparison.deterministic()
        },
    )
    .map_err(|error| error.to_string())
}

fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, String> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 || request.settings.batch_size != WINDOW as u64 {
        return Err("expected one complete trial per observation and a 32-cycle window".into());
    }
    let mut metrics = Vec::new();
    for period in PERIODS_US {
        for report in REPORTS_US {
            for &mode in &request.modes {
                let definition =
                    |name, unit| define(request, &plan, period, report, mode, name, unit);
                match mode {
                    MetricMode::Latency => {
                        let mut samples = Samples::default();
                        let mut run = 0;
                        let evidence = sample_adaptive_average_ns(&plan, || {
                            let (rows, _) = trial(period, report, false);
                            let observation = analyze(&rows);
                            if run % (plan.warmup_operations + plan.iterations)
                                >= plan.warmup_operations
                            {
                                samples.extend(observation);
                            }
                            run += 1;
                        })
                        .map_err(|error| error.to_string())?;
                        if !evidence.record.reached_minimum() {
                            return Err(format!("incomplete timing trials for {period}/{report}"));
                        }
                        metrics.push(
                            MetricValue::from_samples(
                                definition("whole_trial", MetricUnit::Nanoseconds)?,
                                &evidence.samples,
                            )
                            .map_err(|error| error.to_string())?
                            .with_sampling(evidence.record),
                        );
                        for (name, values) in samples.values {
                            let unit = if name.ends_with("_cycles") || name.ends_with("_count") {
                                MetricUnit::Count
                            } else {
                                MetricUnit::Nanoseconds
                            };
                            metrics.push(
                                MetricValue::from_samples(definition(name, unit)?, &values)
                                    .map_err(|e| e.to_string())?,
                            );
                        }
                    }
                    MetricMode::Allocations | MetricMode::Memory => {
                        // Fixed observations. The producer burst uses a held
                        // worker, so its acceptance/rejection counts do not
                        // depend on desktop thread scheduling.
                        for _ in 0..plan.warmup_operations {
                            trial(period, report, true);
                            saturation(period, report);
                        }
                        let (rows, heap) = trial(period, report, true);
                        analyze(&rows);
                        let (heap, tracked_cycles) = heap.expect("worker allocation sample");
                        let burst = saturation(period, report);
                        metrics.push(
                            MetricValue::from_value(
                                definition("worker_tracked_cycle_count", MetricUnit::Count)?,
                                tracked_cycles as f64,
                            )
                            .map_err(|error| error.to_string())?,
                        );
                        let observed = if mode == MetricMode::Allocations {
                            vec![
                                (
                                    "worker_allocations",
                                    MetricUnit::Count,
                                    heap.counters.allocation_count,
                                ),
                                (
                                    "worker_reallocations",
                                    MetricUnit::Count,
                                    heap.counters.reallocation_count,
                                ),
                                (
                                    "worker_deallocations",
                                    MetricUnit::Count,
                                    heap.counters.deallocation_count,
                                ),
                                (
                                    "rejected_burst_producer_allocations",
                                    MetricUnit::Count,
                                    burst.rejected_memory.counters.allocation_count,
                                ),
                                (
                                    "rejected_burst_producer_reallocations",
                                    MetricUnit::Count,
                                    burst.rejected_memory.counters.reallocation_count,
                                ),
                                (
                                    "rejected_burst_producer_deallocations",
                                    MetricUnit::Count,
                                    burst.rejected_memory.counters.deallocation_count,
                                ),
                                (
                                    "accepted_write_allocations",
                                    MetricUnit::Count,
                                    burst.accepted_memory.counters.allocation_count,
                                ),
                                ("burst_accepted", MetricUnit::Count, burst.accepted),
                                ("burst_busy", MetricUnit::Count, burst.busy),
                                ("burst_independent", MetricUnit::Count, burst.independent),
                                ("burst_recovery", MetricUnit::Count, burst.recovery),
                            ]
                        } else {
                            vec![
                                ("worker_peak", MetricUnit::Bytes, heap.peak_bytes),
                                (
                                    "accepted_write_peak",
                                    MetricUnit::Bytes,
                                    burst.accepted_memory.peak_bytes,
                                ),
                                (
                                    "worker_allocated_bytes",
                                    MetricUnit::Bytes,
                                    heap.counters.allocated_bytes,
                                ),
                                (
                                    "worker_reallocated_bytes",
                                    MetricUnit::Bytes,
                                    heap.counters.reallocated_bytes,
                                ),
                                (
                                    "worker_deallocated_bytes",
                                    MetricUnit::Bytes,
                                    heap.counters.deallocated_bytes,
                                ),
                                (
                                    "rejected_burst_producer_peak",
                                    MetricUnit::Bytes,
                                    burst.rejected_memory.peak_bytes,
                                ),
                                (
                                    "rejected_burst_producer_allocated_bytes",
                                    MetricUnit::Bytes,
                                    burst.rejected_memory.counters.allocated_bytes,
                                ),
                                (
                                    "rejected_burst_producer_reallocated_bytes",
                                    MetricUnit::Bytes,
                                    burst.rejected_memory.counters.reallocated_bytes,
                                ),
                                (
                                    "rejected_burst_producer_deallocated_bytes",
                                    MetricUnit::Bytes,
                                    burst.rejected_memory.counters.deallocated_bytes,
                                ),
                            ]
                        };
                        if mode == MetricMode::Memory {
                            for (name, bytes) in [
                                (
                                    "rejected_burst_midpoint_retained",
                                    burst.rejected_midpoint_bytes,
                                ),
                                (
                                    "rejected_burst_final_retained",
                                    burst.rejected_memory.current_bytes,
                                ),
                            ] {
                                metrics.push(
                                    MetricValue::from_value(
                                        definition(name, MetricUnit::Bytes)?,
                                        bytes as f64,
                                    )
                                    .map_err(|error| error.to_string())?,
                                );
                            }
                        }
                        for (name, unit, value) in observed {
                            metrics.push(
                                MetricValue::from_value(definition(name, unit)?, value as f64)
                                    .map_err(|e| e.to_string())?,
                            );
                        }
                    }
                    _ => return Err(format!("unsupported mode {mode:?}")),
                }
            }
        }
    }
    Ok(metrics)
}

fn main() {
    initialize();
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else if std::env::args().any(|arg| arg == "--smoke") {
        for period in PERIODS_US {
            for report in REPORTS_US {
                let (trace, heap) = trial(period, report, true);
                analyze(&trace);
                let (heap, tracked_cycles) = heap.unwrap();
                assert!(tracked_cycles > 0);
                assert_eq!(heap.counters, Default::default());
                saturation(period, report);
            }
        }
        println!("Process latency workloads completed.");
    } else {
        println!("Run process_latency through boundless-benchmark.");
    }
}
