//! Deterministic CAM planning workloads and machine-readable observations.

#[path = "cam_stress/mod.rs"]
mod cam_stress;

use boundless_sdk::prelude::*;
use cam_stress::{Workload, run_workload};

/**
 * Exercise compact circle, spiral, raster, surface and adversarial workloads.
 */
#[test]
fn deterministic_cam_workloads_report_csv_statistics() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()?;
    let workloads = [
        Workload::circle(100, false, false),
        Workload::circle(100, true, false),
        Workload::circle(128, true, false),
        Workload::spiral(96, false),
        Workload::spiral(96, true),
        Workload::planar_spiral(96),
        Workload::raster(40),
        Workload::surface(96),
        Workload::adversarial(96),
    ];
    println!("{}", cam_stress::CSV_HEADER);
    for workload in workloads {
        let statistics = run_workload(&axes, workload)?;
        println!("{}", statistics.csv_record());
        statistics.assert_valid();
    }
    Ok(())
}

/**
 * Run dedicated release-mode circle sizes through one hundred thousand blocks.
 */
#[test]
#[ignore = "large deterministic CAM stress; run with cargo test --release -- --ignored"]
fn large_discretized_circles_report_csv_statistics() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()?;
    println!("{}", cam_stress::CSV_HEADER);
    for segments in [1_000, 10_000, 100_000] {
        let statistics = run_workload(&axes, Workload::circle(segments, true, false))?;
        println!("{}", statistics.csv_record());
        statistics.assert_valid();
    }
    Ok(())
}
