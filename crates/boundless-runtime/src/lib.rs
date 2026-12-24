#![doc = include_str!("../README.md")]
#![forbid(unsafe_code)]

mod context;
mod diagnostic;
mod program;
mod runner;

#[cfg(test)]
mod bridge_tests;

pub use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, OnlineMotion,
    OnlineMotionState, PathElement, ReactiveCircularPath, ReactiveGeometricPath,
    ReactiveLinearPath, ReactivePathError, ReactivePolyline,
};
pub use diagnostic::{Diagnostic, RuntimeError};
pub use program::{Program, compile};
pub use runner::{Limits, run, run_controlled};
