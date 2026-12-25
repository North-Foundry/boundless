//! Composition factories for the official Boundless G-code dialects.

mod standard;

pub use standard::{standard, standard_with_coordinates, standard_with_initial_mode};
