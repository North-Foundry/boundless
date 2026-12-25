//! Standard EDM geometry strategies built exclusively on the public SDK.

mod radial_vectors;

/// Public SDK axis space for constructing the common origin.
pub use boundless_sdk::AxisSpace;
pub use radial_vectors::{
    RadialDirection, RadialVectorConfig, RadialVectorError, generate_radial_vectors,
};
