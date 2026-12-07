//! Runtime-dimensional Euclidean vectors and affine points.
#![forbid(unsafe_code)]

mod error;
mod point;
mod scalar;
mod tolerance;
mod vector;

pub use error::MathError;
pub use point::Point;
pub use scalar::{Scalar, interpolate_component};
pub use tolerance::Tolerance;
pub use vector::Vector;
