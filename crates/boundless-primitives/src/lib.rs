//! Shared motion implementations used by the producer and standard facade.
#![forbid(unsafe_code)]

pub mod gcode;
pub mod look_ahead;
pub mod primitives;
pub mod profiles;

pub use look_ahead::{ExactStopLookAhead, ForwardBackwardLookAhead};
pub use primitives::{Dwell, LinearMovement, LinearMovementBuilder, TimedMovementPrimitive};
pub use profiles::{
    ConstantVelocityProfile, SCurveMotionLaw, SCurveProfile, TrapezoidalProfileGenerator,
    TrapezoidalVelocityProfile,
};

pub mod streaming;
pub use streaming::{AdaptiveWindow, FixedWindow};

mod virtual_bus;
pub use virtual_bus::VirtualBus;
