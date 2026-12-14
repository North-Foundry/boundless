//! Indexed affine workloads shared by batch and future streaming measurements.

use boundless_sdk::prelude::*;
use boundless_standard::{SCurveMotionLaw, TrapezoidalProfileGenerator};
use serde::Serialize;

use super::Result;

#[derive(Clone, Copy, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum Law {
    Trapezoidal,
    SCurve,
}

impl Law {
    /**
     * Resolve the standard law through its public SDK interface.
     */
    pub(super) fn implementation(self) -> &'static dyn MotionLaw {
        match self {
            Self::Trapezoidal => &TrapezoidalProfileGenerator,
            Self::SCurve => &SCurveMotionLaw,
        }
    }
}

#[derive(Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub(super) enum Workload {
    Collinear,
    Cam,
    Feeds,
    Stops,
    LongRange,
}

#[derive(Clone, Copy, Serialize)]
pub(super) struct Case {
    pub(super) blocks: usize,
    pub(super) axes: usize,
    pub(super) law: Law,
    pub(super) workload: Workload,
}

pub(super) struct Program {
    pub(super) limits: AxisKinematicLimits,
    axes: AxisSpace,
    workload: Workload,
}

impl Program {
    /**
     * Build a homogeneous all-moving axis space and immutable limits.
     */
    pub(super) fn new(case: Case) -> Result<Self> {
        let names: Vec<_> = (0..case.axes).map(|axis| format!("A{axis}")).collect();
        let axes = names
            .iter()
            .fold(AxisSpace::builder(), |builder, name| {
                builder.linear(name.as_str())
            })
            .build()?;
        let (acceleration, deceleration) = if case.workload == Workload::LongRange {
            (1.0, 0.5)
        } else {
            (800.0, 600.0)
        };
        let mut limit = AxisKinematicLimit::default()
            .with_velocity(120.0)?
            .with_acceleration(acceleration)?
            .with_deceleration(deceleration)?;
        if matches!(case.law, Law::SCurve) {
            limit = limit.with_jerk(10_000.0)?;
        }
        let limits = names
            .iter()
            .fold(
                AxisKinematicLimits::builder(axes.clone()),
                |builder, name| builder.axis(name.as_str(), limit),
            )
            .build()?;
        Ok(Self {
            limits,
            axes,
            workload: case.workload,
        })
    }

    /**
     * Generate one exact-path block from its stable index without retaining history.
     */
    pub(super) fn block(&self, index: usize) -> Result<MotionBlock> {
        let position = |waypoint| {
            self.axes.position(
                (0..self.axes.dimension())
                    .map(|axis| self.coordinate(waypoint, axis))
                    .collect::<Vec<_>>(),
            )
        };
        let path = LinearPath::new(position(index)?, position(index + 1)?)?;
        let feed = match self.workload {
            Workload::Cam => 40.0,
            Workload::Feeds => [20.0, 90.0, 35.0, 110.0][index % 4],
            Workload::LongRange => 110.0,
            _ => 75.0,
        };
        let block = MotionBlock::new(path, FeedRate::millimeters_per_second(feed)?);
        Ok(
            if self.workload == Workload::Stops && (index + 1).is_multiple_of(8) {
                block.stop_after()
            } else {
                block
            },
        )
    }

    /**
     * Generate exactly representable affine coordinates and periodic CAM-like corners.
     */
    pub(super) fn coordinate(&self, waypoint: usize, axis: usize) -> f64 {
        let distance = match self.workload {
            Workload::Cam => {
                let offset = [0.0, 1.0, 3.0, 4.0, 8.0, 9.0, 11.0, 12.0][waypoint % 8];
                let along = (16.0 * (waypoint / 8) as f64 + offset) / 128.0;
                if axis.is_multiple_of(2) {
                    return along;
                }
                return -along + if waypoint % 16 >= 8 { 1.0 / 128.0 } else { 0.0 };
            }
            Workload::LongRange => waypoint as f64 / 64.0,
            _ => waypoint as f64,
        };
        if axis.is_multiple_of(2) {
            distance
        } else {
            -distance
        }
    }
}
