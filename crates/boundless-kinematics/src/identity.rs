use std::fmt;
use std::sync::atomic::{AtomicU64, Ordering};

use crate::KinematicsError;

/** Process-wide source of unique mechanical model identities. */
static NEXT_MODEL_IDENTITY: AtomicU64 = AtomicU64::new(1);

/// Identity of one constructed mechanical model graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ModelIdentity(u64);

impl ModelIdentity {
    /**
     * Allocate a process-unique model identity. The counter skips zero on the
     * practically unreachable 64-bit wrap boundary.
     */
    pub fn fresh() -> Self {
        loop {
            let value = NEXT_MODEL_IDENTITY.fetch_add(1, Ordering::Relaxed);
            if value != 0 {
                return Self(value);
            }
        }
    }

    /**
     * Return the opaque numeric identity value for diagnostics.
     */
    pub const fn value(self) -> u64 {
        self.0
    }
}

/**
 * Define a strongly typed identity owned by one model and indexed by insertion order.
 */
macro_rules! entity_identity {
    ($name:ident, $description:literal) => {
        #[doc = $description]
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name {
            model: ModelIdentity,
            index: u32,
        }

        impl $name {
            /**
             * Create a checked identity for one model and insertion index.
             */
            pub(crate) fn new(model: ModelIdentity, index: usize) -> Result<Self, KinematicsError> {
                let index = u32::try_from(index).map_err(|_| KinematicsError::IdentityExhausted)?;
                Ok(Self { model, index })
            }

            /**
             * Return the owning model identity.
             */
            pub const fn model(self) -> ModelIdentity {
                self.model
            }

            /**
             * Return the zero-based insertion index within the model.
             */
            pub const fn index(self) -> usize {
                self.index as usize
            }
        }
    };
}

entity_identity!(LinkId, "Identity of a rigid mechanical link.");
entity_identity!(JointId, "Identity of a mechanical joint.");
entity_identity!(
    FrameId,
    "Identity of a coordinate frame attached to a link."
);
entity_identity!(
    ActuatorId,
    "Identity of an independently controlled actuator coordinate."
);
entity_identity!(ConstraintId, "Identity of a mechanical constraint.");
entity_identity!(
    TransmissionId,
    "Identity of an actuator-to-joint transmission."
);

/**
 * Render a model identity as a compact diagnostic value.
 */
impl fmt::Display for ModelIdentity {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(formatter, "model-{}", self.0)
    }
}
