//! Virtual EDM signal device. No process physics or axis control.
mod simulator;

pub use simulator::{EdmControl, EdmScenarioStep, EdmSimulator, EdmSimulatorBuilder};
