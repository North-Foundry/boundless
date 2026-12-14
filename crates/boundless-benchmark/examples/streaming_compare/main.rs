//! Compare full rolling recomputation with production incremental and adaptive planning.

#[path = "../streaming_baseline/clock.rs"]
mod clock;
#[path = "../streaming_baseline/fixture.rs"]
mod fixture;
#[path = "../streaming_baseline/heap.rs"]
mod heap;
mod metrics;
mod naive;
mod online;

use std::error::Error;
use std::io::{self, Write};
use std::time::Duration;

use fixture::{Case, Law, Workload};
use metrics::{Metrics, Mode};
use serde::Serialize;
use serde_json::json;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
enum Variant {
    Naive,
    Incremental,
    Certified,
    Adaptive,
}

struct Configuration {
    mode: Mode,
    variant: Variant,
    case: Case,
    capacity: usize,
    microbatch: usize,
    batch_trajectory_ns: Option<u64>,
    target: Duration,
    commit: Duration,
}

impl Configuration {
    /**
     * Parse one bounded comparison case. Batch reference duration is supplied by a separate run.
     */
    fn parse() -> Result<Self> {
        let arguments = std::env::args().skip(1).collect::<Vec<_>>();
        let [
            mode,
            variant,
            blocks,
            axes,
            law,
            workload,
            capacity,
            microbatch,
            options @ ..,
        ] = arguments.as_slice()
        else {
            return Err("usage: streaming_compare timing|allocations naive|incremental|certified|adaptive blocks axes law workload capacity microbatch [batch_trajectory_ns|- [target_horizon_ms commit_horizon_ms]]".into());
        };
        let (batch_duration, target, commit) = match options {
            [] => (None, 2_000, 50),
            [duration] => (Some(duration), 2_000, 50),
            [duration, target, commit] => (Some(duration), target.parse()?, commit.parse()?),
            _ => return Err("provide both adaptive horizons or use both defaults".into()),
        };
        let configuration = Self {
            mode: match mode.as_str() {
                "timing" => Mode::Timing,
                "allocations" => Mode::Allocations,
                _ => return Err("unknown mode".into()),
            },
            variant: match variant.as_str() {
                "naive" => Variant::Naive,
                "incremental" => Variant::Incremental,
                "certified" => Variant::Certified,
                "adaptive" => Variant::Adaptive,
                _ => return Err("unknown variant".into()),
            },
            case: Case {
                blocks: blocks.parse()?,
                axes: axes.parse()?,
                law: match law.as_str() {
                    "trapezoidal" => Law::Trapezoidal,
                    "s_curve" => Law::SCurve,
                    _ => return Err("unknown law".into()),
                },
                workload: match workload.as_str() {
                    "collinear" => Workload::Collinear,
                    "cam" => Workload::Cam,
                    "feeds" => Workload::Feeds,
                    "stops" => Workload::Stops,
                    "long_range" => Workload::LongRange,
                    _ => return Err("unknown workload".into()),
                },
            },
            capacity: capacity.parse()?,
            microbatch: microbatch.parse()?,
            batch_trajectory_ns: batch_duration
                .filter(|duration| duration.as_str() != "-")
                .map(|duration| duration.parse())
                .transpose()?,
            target: Duration::from_millis(target),
            commit: Duration::from_millis(commit),
        };
        if !(1..=1_000_000).contains(&configuration.case.blocks)
            || !(1..=64).contains(&configuration.case.axes)
            || !(1..=4_096).contains(&configuration.capacity)
            || !(1..=configuration.capacity).contains(&configuration.microbatch)
            || configuration.batch_trajectory_ns == Some(0)
            || configuration.commit > configuration.target
        {
            return Err("expected 1..=1000000 blocks, 1..=64 axes, 1..=4096 capacity, microbatch within capacity, positive reference duration, and commit horizon within target horizon".into());
        }
        Ok(configuration)
    }
}

/**
 * Run one case in a fresh process and emit a machine-readable comparison row.
 */
fn main() -> Result<()> {
    let configuration = Configuration::parse()?;
    let mut metrics = Metrics::new(configuration.mode);
    let run = match configuration.variant {
        Variant::Naive => naive::run(&configuration, &mut metrics),
        Variant::Incremental | Variant::Certified | Variant::Adaptive => {
            online::run(&configuration, &mut metrics)
        }
    }?;
    let motion_ns = run["trajectory_ns"]
        .as_u64()
        .ok_or("trajectory does not fit u64 nanoseconds")?;
    let report = json!({"schema": 1, "case": configuration.case, "mode": configuration.mode.label(),
        "variant": configuration.variant, "capacity": configuration.capacity, "microbatch": configuration.microbatch,
        "target_horizon_ms": (configuration.variant == Variant::Adaptive).then_some(configuration.target.as_millis()),
        "commit_horizon_ms": (configuration.variant == Variant::Adaptive).then_some(configuration.commit.as_millis()),
        "batch_trajectory_ns": configuration.batch_trajectory_ns,
        "trajectory_ratio_to_batch": configuration.batch_trajectory_ns.map(|batch| motion_ns as f64 / batch as f64),
        "run": run, "measurement": metrics.report(configuration.case.blocks)});
    let mut output = io::stdout().lock();
    serde_json::to_writer(&mut output, &report)?;
    output.write_all(b"\n")?;
    Ok(())
}
