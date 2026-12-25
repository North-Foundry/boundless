//! Batch contracts for a single-owner cyclic drive bus.
#![forbid(unsafe_code)]
mod bus;
pub use bus::{Axis, Bus, DriveFault, DriveState, Feedback, Setpoint};
mod process;
pub use process::{Channels, ProcessInputs, ProcessLayout, ProcessOutputs, Sample};
