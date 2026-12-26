#![doc = include_str!("../README.md")]
#![forbid(unsafe_code)]

mod context;
mod diagnostic;
mod program;
mod runner;
mod setup;

#[cfg(test)]
mod bridge_tests;

pub use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, OnlineMotion,
    OnlineMotionState, PathElement, ReactiveCircularPath, ReactiveGeometricPath,
    ReactiveLinearPath, ReactivePathError, ReactivePolyline,
};
pub use context::InstructionContext;
pub use diagnostic::{Diagnostic, RuntimeError};
pub use program::Program;
pub use runner::{Limits, OrderedEvent, PlanningSession, run, run_controlled};
pub use setup::{Runtime, RuntimeBuilder, SetupError};

mod execution;
pub use execution::execute_instruction;
