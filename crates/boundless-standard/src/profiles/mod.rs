//! Standard temporal motion profiles and generation strategies.

mod constant_velocity;
mod trapezoidal_generator;
mod trapezoidal_velocity;

pub use constant_velocity::ConstantVelocityProfile;
pub use trapezoidal_generator::TrapezoidalProfileGenerator;
pub use trapezoidal_velocity::TrapezoidalVelocityProfile;
