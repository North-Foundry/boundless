//! Batch contracts for a single-owner cyclic drive bus.
#![forbid(unsafe_code)]
mod bus;
pub use bus::{Axis, Bus, DriveFault, DriveState, Feedback, Setpoint};
mod channel;
pub use channel::{ChannelLayout, ChannelValue, Input, LayoutBuilder, LayoutId, Output};
mod process;
pub use process::{Channels, InputWriters, ProcessInputs, ProcessLayout, ProcessOutputs, Sample};
