//! Bounded latency sampling and requested heap accounting by operation.

use std::hint::black_box;
use std::time::Instant;

use serde_json::{Value, json};

use super::{
    clock::thread_cpu_ns,
    heap::{self, Heap},
};

const RESERVOIR_SIZE: usize = 8_192;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Mode {
    Timing,
    Allocations,
}

impl Mode {
    /**
     * Return the stable result label for the selected measurement mode.
     */
    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Timing => "timing",
            Self::Allocations => "allocations",
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Phase {
    Setup,
    Input,
    PrepareBlock,
    Plan,
    Publish,
    Reclaim,
    TickActivation,
    TickSteady,
    TickBoundary,
    TickAdvance,
    Teardown,
}

const PHASES: [Phase; 11] = [
    Phase::Setup,
    Phase::Input,
    Phase::PrepareBlock,
    Phase::Plan,
    Phase::Publish,
    Phase::Reclaim,
    Phase::TickActivation,
    Phase::TickSteady,
    Phase::TickBoundary,
    Phase::TickAdvance,
    Phase::Teardown,
];

impl Phase {
    /**
     * Label the operation boundary shared by timing and allocation modes.
     */
    fn label(self) -> &'static str {
        match self {
            Self::Setup => "setup",
            Self::Input => "input",
            Self::PrepareBlock => "prepare_block",
            Self::Plan => "plan",
            Self::Publish => "publish",
            Self::Reclaim => "reclaim",
            Self::TickActivation => "tick_activation",
            Self::TickSteady => "tick_steady",
            Self::TickBoundary => "tick_boundary",
            Self::TickAdvance => "tick_advance",
            Self::Teardown => "teardown",
        }
    }
}

#[derive(Default)]
struct Latency {
    count: u64,
    total_ns: u64,
    max_ns: u64,
    reservoir: Vec<u64>,
    random: u64,
}

impl Latency {
    /**
     * Retain a deterministic uniform reservoir while keeping exact count, sum and maximum.
     */
    fn record(&mut self, wall_ns: u64) {
        self.count += 1;
        self.total_ns += wall_ns;
        self.max_ns = self.max_ns.max(wall_ns);
        if self.reservoir.len() < RESERVOIR_SIZE {
            self.reservoir.push(wall_ns);
        } else {
            // SplitMix64 produces one reproducible pseudorandom index per advanced observation.
            self.random = self.random.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut value = self.random;
            value = (value ^ (value >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            value = (value ^ (value >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            let index =
                ((u128::from(value ^ (value >> 31)) * u128::from(self.count)) >> 64) as usize;
            if index < RESERVOIR_SIZE {
                self.reservoir[index] = wall_ns;
            }
        }
    }

    /**
     * Report nearest-rank percentiles and an exact observed maximum.
     */
    fn report(&mut self) -> Value {
        self.reservoir.sort_unstable();
        let count = self.reservoir.len();
        let percentile = |numerator: usize, minimum: usize| {
            (count >= minimum).then(|| self.reservoir[(count * numerator).div_ceil(100) - 1])
        };
        json!({"operations": self.count, "percentile_samples": count,
            "total_wall_ns": self.total_ns, "median_ns": percentile(50, 1),
            "p95_ns": percentile(95, 20), "p99_ns": percentile(99, 100),
            "max_observed_ns": (self.count != 0).then_some(self.max_ns)})
    }
}

#[derive(Default)]
struct Observation {
    latency: Latency,
    heap: Heap,
    count: u64,
    peak_transient_bytes: i64,
}

pub(super) struct Metrics {
    mode: Mode,
    phases: [Observation; PHASES.len()],
    heap: Heap,
    last_retained_bytes: Option<i64>,
    max_retained_bytes: i64,
    cpu_ns: Option<u64>,
    update_latency: Latency,
    pending_planning_ns: u64,
    startup: Instant,
    first_publication_ns: Option<u64>,
}

impl Metrics {
    /**
     * Create bounded reporting state. No hooks are enabled outside measured operations.
     */
    pub(super) fn new(mode: Mode) -> Self {
        Self {
            mode,
            phases: std::array::from_fn(|_| Observation::default()),
            heap: Heap::default(),
            last_retained_bytes: None,
            max_retained_bytes: 0,
            cpu_ns: (mode == Mode::Timing).then_some(0),
            update_latency: Latency::default(),
            pending_planning_ns: 0,
            startup: Instant::now(),
            first_publication_ns: None,
        }
    }

    /**
     * Measure an operation without including destruction of its return value.
     */
    pub(super) fn observe<T>(&mut self, phase: Phase, operation: impl FnOnce() -> T) -> T {
        let record = &mut self.phases[phase as usize];
        record.count += 1;
        let planning = matches!(phase, Phase::PrepareBlock | Phase::Plan);
        match self.mode {
            Mode::Timing => {
                let thread_before = planning.then(thread_cpu_ns).flatten();
                let started = Instant::now();
                let result = black_box(operation());
                let elapsed_ns = started.elapsed().as_nanos() as u64;
                if planning {
                    self.cpu_ns = self
                        .cpu_ns
                        .zip(thread_before.zip(thread_cpu_ns()))
                        .map(|(total, (before, after))| total + after - before);
                }
                if planning {
                    self.pending_planning_ns += elapsed_ns;
                }
                if phase == Phase::Plan {
                    self.update_latency
                        .record(std::mem::take(&mut self.pending_planning_ns));
                }
                record.latency.record(elapsed_ns);
                result
            }
            Mode::Allocations => {
                let (result, observed) = heap::measure(|| black_box(operation()));
                if matches!(
                    phase,
                    Phase::TickActivation
                        | Phase::TickSteady
                        | Phase::TickBoundary
                        | Phase::TickAdvance
                ) {
                    assert!(
                        observed == Heap::default(),
                        "prepared streaming tick performed heap activity"
                    );
                }
                record.peak_transient_bytes = record
                    .peak_transient_bytes
                    .max(observed.peak_above_return());
                record.heap.append(observed);
                self.heap.append(observed);
                if phase != Phase::Teardown {
                    self.max_retained_bytes = self.max_retained_bytes.max(self.heap.net());
                    self.last_retained_bytes = Some(self.heap.net());
                }
                result
            }
        }
    }

    /**
     * Mark the first availability of an executable continuation.
     */
    pub(super) fn first_executable(&mut self) {
        if self.mode == Mode::Timing && self.first_publication_ns.is_none() {
            self.first_publication_ns = Some(self.startup.elapsed().as_nanos() as u64);
        }
    }

    /**
     * Report operation scopes, total planning CPU and memory retained before teardown.
     */
    pub(super) fn report(&mut self, blocks: usize) -> Value {
        let plan_wall = self.phases[Phase::PrepareBlock as usize].latency.total_ns
            + self.phases[Phase::Plan as usize].latency.total_ns;
        let phases: serde_json::Map<String, Value> = PHASES.into_iter().map(|phase| {
            let record = &mut self.phases[phase as usize];
            let report = match self.mode {
                Mode::Timing => record.latency.report(),
                Mode::Allocations => json!({"operations": record.count,
                    "heap": record.heap, "peak_transient_above_operation_return_bytes": record.peak_transient_bytes}),
            };
            (phase.label().to_owned(), report)
        }).collect();
        json!({
            "time_to_first_executable_ns": self.first_publication_ns,
            "planning_thread_cpu_ns": self.cpu_ns,
            "planning_update_latency": (self.mode == Mode::Timing).then(|| self.update_latency.report()),
            "total_planning_wall_ns": (self.mode == Mode::Timing).then_some(plan_wall),
            "blocks_per_planning_wall_second": (plan_wall > 0).then(|| blocks as f64 * 1e9 / plan_wall as f64),
            "max_retained_at_operation_boundaries_bytes": (self.mode == Mode::Allocations).then_some(self.max_retained_bytes),
            "retained_before_teardown_bytes": self.last_retained_bytes,
            "heap_including_teardown": (self.mode == Mode::Allocations).then_some(self.heap),
            "phases": phases,
        })
    }
}
