use crate::KinematicsError;
use crate::identity::{
    ActuatorId, ConstraintId, FrameId, JointId, LinkId, ModelIdentity, TransmissionId,
};

/// Mapping from identities in an inserted subgraph to identities in its host.
#[derive(Clone, Debug)]
pub struct SubgraphMapping {
    source_model: ModelIdentity,
    target_model: ModelIdentity,
    links: Vec<LinkId>,
    joints: Vec<JointId>,
    frames: Vec<FrameId>,
    actuators: Vec<ActuatorId>,
    constraints: Vec<ConstraintId>,
    transmissions: Vec<TransmissionId>,
}

impl SubgraphMapping {
    /**
     * Create a remapping table for one source and destination model.
     */
    pub(crate) fn new(
        source_model: ModelIdentity,
        target_model: ModelIdentity,
        identities: SubgraphIdentities,
    ) -> Self {
        Self {
            source_model,
            target_model,
            links: identities.links,
            joints: identities.joints,
            frames: identities.frames,
            actuators: identities.actuators,
            constraints: identities.constraints,
            transmissions: identities.transmissions,
        }
    }

    /**
     * Return the original subgraph model identity.
     */
    pub const fn source_model(&self) -> ModelIdentity {
        self.source_model
    }

    /**
     * Return the destination model identity.
     */
    pub const fn target_model(&self) -> ModelIdentity {
        self.target_model
    }

    /**
     * Resolve one source link identity into the destination model.
     */
    pub fn link(&self, source: LinkId) -> Result<LinkId, KinematicsError> {
        self.resolve(source.model(), source.index(), &self.links)
            .copied()
    }

    /**
     * Resolve one source joint identity into the destination model.
     */
    pub fn joint(&self, source: JointId) -> Result<JointId, KinematicsError> {
        self.resolve(source.model(), source.index(), &self.joints)
            .copied()
    }

    /**
     * Resolve one source frame identity into the destination model.
     */
    pub fn frame(&self, source: FrameId) -> Result<FrameId, KinematicsError> {
        self.resolve(source.model(), source.index(), &self.frames)
            .copied()
    }

    /**
     * Resolve one source actuator identity into the destination model.
     */
    pub fn actuator(&self, source: ActuatorId) -> Result<ActuatorId, KinematicsError> {
        self.resolve(source.model(), source.index(), &self.actuators)
            .copied()
    }

    /**
     * Resolve one source constraint identity into the destination model.
     */
    pub fn constraint(&self, source: ConstraintId) -> Result<ConstraintId, KinematicsError> {
        self.resolve(source.model(), source.index(), &self.constraints)
            .copied()
    }

    /**
     * Resolve one source transmission identity into the destination model.
     */
    pub fn transmission(&self, source: TransmissionId) -> Result<TransmissionId, KinematicsError> {
        self.resolve(source.model(), source.index(), &self.transmissions)
            .copied()
    }

    /**
     * Reject cross-model references and indexes outside the remapped subgraph.
     */
    fn resolve<'a, T: Copy>(
        &self,
        model: ModelIdentity,
        index: usize,
        identities: &'a [T],
    ) -> Result<&'a T, KinematicsError> {
        if model != self.source_model {
            return Err(KinematicsError::InvalidModelIdentity {
                expected: self.source_model,
                actual: model,
            });
        }
        identities.get(index).ok_or(KinematicsError::InvalidGraph {
            reason: "subgraph identity index is outside the inserted graph".to_owned(),
        })
    }
}

/// Remapped identity tables for one inserted subgraph.
pub(crate) struct SubgraphIdentities {
    pub(crate) links: Vec<LinkId>,
    pub(crate) joints: Vec<JointId>,
    pub(crate) frames: Vec<FrameId>,
    pub(crate) actuators: Vec<ActuatorId>,
    pub(crate) constraints: Vec<ConstraintId>,
    pub(crate) transmissions: Vec<TransmissionId>,
}
