//! Finite temporal progression contracts independent of geometry.

mod motion_profile;
mod profile_error;
mod profile_generator;
mod profile_sample;
mod uniform_profile;

pub use motion_profile::MotionProfile;
pub use profile_error::{ProfileDerivative, ProfileError};
pub use profile_generator::MotionProfileGenerator;
pub use profile_sample::{ProfileSample, validate_profile_sample};

pub(crate) use uniform_profile::UniformProfile;
