//! Batch contracts for a single-owner cyclic drive bus.
#![forbid(unsafe_code)]
mod bus;
pub use bus::{Axis, Bus, DriveFault, DriveState, Feedback, ProcessInputs, Setpoint};
