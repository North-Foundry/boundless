//! Reference machines constructed entirely from generic graph primitives.

mod bed_slinger;
mod rotary;

pub use bed_slinger::{
    BedSlinger, BedSlingerActuators, BedSlingerBuilder, BedSlingerFrames, BedSlingerJoints,
};
pub use rotary::{
    CartesianXYZCHead, CartesianXYZCHeadKind, CartesianXYZCTable, CartesianXYZCTableKind,
    RotaryActuators, RotaryBuilder, RotaryConfiguration, RotaryFrames, RotaryJoints, RotationSense,
};
