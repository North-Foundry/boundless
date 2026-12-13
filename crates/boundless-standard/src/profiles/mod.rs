//! Standard temporal motion profiles and generation strategies.

mod constant_velocity;
mod s_curve;
mod timing;
mod trapezoidal_generator;
mod trapezoidal_velocity;

pub use constant_velocity::ConstantVelocityProfile;
pub use s_curve::{SCurveMotionLaw, SCurveProfile};
pub use trapezoidal_generator::TrapezoidalProfileGenerator;
pub use trapezoidal_velocity::TrapezoidalVelocityProfile;
