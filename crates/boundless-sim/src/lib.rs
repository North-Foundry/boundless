//! Virtual machines and process devices for the production CNC.
#![forbid(unsafe_code)]

mod bus;
pub mod trace;

pub use bus::VirtualBus;
