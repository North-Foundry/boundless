//! Editable mechanical topology and deterministic graph composition.

mod builder;
mod frame;
mod joint;
mod link;
mod mapping;

use std::collections::BTreeSet;
use std::sync::Arc;

pub use builder::KinematicGraphBuilder;
pub use frame::Frame;
pub(crate) use joint::JointSpec;
pub use joint::{Joint, JointControl, JointTopology};
pub use link::Link;
pub(crate) use mapping::SubgraphIdentities;
pub use mapping::SubgraphMapping;

use crate::KinematicsError;
use crate::actuators::Actuator;
use crate::constraints::KinematicConstraint;
use crate::identity::{
    ActuatorId, ConstraintId, FrameId, JointId, LinkId, ModelIdentity, TransmissionId,
};
use crate::transmissions::Transmission;

/// A selected contiguous range of joint position coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct JointCoordinateTarget {
    joint: JointId,
    start: usize,
    length: usize,
}

impl JointCoordinateTarget {
    /**
     * Select a positive-length coordinate range within one joint.
     */
    pub fn new(joint: JointId, start: usize, length: usize) -> Result<Self, KinematicsError> {
        if length == 0 {
            return Err(KinematicsError::InvalidTransmission {
                reason: "joint coordinate target must not be empty".to_owned(),
            });
        }
        start
            .checked_add(length)
            .ok_or(KinematicsError::InvalidTransmission {
                reason: "joint coordinate target overflowed".to_owned(),
            })?;
        Ok(Self {
            joint,
            start,
            length,
        })
    }

    /**
     * Return the target joint identity.
     */
    pub const fn joint(self) -> JointId {
        self.joint
    }

    /**
     * Return the zero-based start coordinate.
     */
    pub const fn start(self) -> usize {
        self.start
    }

    /**
     * Return the selected coordinate count.
     */
    pub const fn length(self) -> usize {
        self.length
    }
}

/// One actuator-to-joint transmission mount in the graph.
#[derive(Clone)]
pub struct TransmissionMount {
    id: TransmissionId,
    actuator: ActuatorId,
    transmission: Arc<dyn Transmission>,
    targets: Vec<JointCoordinateTarget>,
}

impl TransmissionMount {
    /**
     * Return the transmission identity.
     */
    pub const fn id(&self) -> TransmissionId {
        self.id
    }

    /**
     * Return the driving actuator identity.
     */
    pub const fn actuator(&self) -> ActuatorId {
        self.actuator
    }

    /**
     * Borrow the coordinate mapping.
     */
    pub fn transmission(&self) -> &dyn Transmission {
        self.transmission.as_ref()
    }

    /**
     * Borrow the shared transmission implementation handle.
     */
    pub(crate) fn shared_transmission(&self) -> Arc<dyn Transmission> {
        Arc::clone(&self.transmission)
    }

    /**
     * Borrow the targeted joint coordinate ranges.
     */
    pub fn targets(&self) -> &[JointCoordinateTarget] {
        &self.targets
    }
}

/// One named mechanical constraint mount in the graph.
#[derive(Clone)]
pub struct ConstraintMount {
    id: ConstraintId,
    name: String,
    constraint: Arc<dyn KinematicConstraint>,
}

impl ConstraintMount {
    /**
     * Return the constraint identity.
     */
    pub const fn id(&self) -> ConstraintId {
        self.id
    }

    /**
     * Return the constraint name.
     */
    pub fn name(&self) -> &str {
        &self.name
    }

    /**
     * Borrow the constraint implementation.
     */
    pub fn constraint(&self) -> &dyn KinematicConstraint {
        self.constraint.as_ref()
    }

    /**
     * Borrow the shared constraint handle.
     */
    pub(crate) fn shared_constraint(&self) -> Arc<dyn KinematicConstraint> {
        Arc::clone(&self.constraint)
    }
}

/// A validated mechanical topology containing links, joints, frames,
/// actuators, transmissions, and constraints.
#[derive(Clone)]
pub struct KinematicGraph {
    model: ModelIdentity,
    root: LinkId,
    links: Vec<Link>,
    joints: Vec<Joint>,
    frames: Vec<Frame>,
    actuators: Vec<Actuator>,
    transmissions: Vec<TransmissionMount>,
    constraints: Vec<ConstraintMount>,
}

/// Owned collections used to freeze one validated graph snapshot.
pub(crate) struct KinematicGraphParts {
    pub(crate) model: ModelIdentity,
    pub(crate) root: LinkId,
    pub(crate) links: Vec<Link>,
    pub(crate) joints: Vec<Joint>,
    pub(crate) frames: Vec<Frame>,
    pub(crate) actuators: Vec<Actuator>,
    pub(crate) transmissions: Vec<TransmissionMount>,
    pub(crate) constraints: Vec<ConstraintMount>,
}

impl KinematicGraph {
    /**
     * Return the model identity shared by every entity in this graph.
     */
    pub const fn model_identity(&self) -> ModelIdentity {
        self.model
    }

    /**
     * Return the designated world/root link.
     */
    pub const fn root(&self) -> LinkId {
        self.root
    }

    /**
     * Borrow all links in deterministic insertion order.
     */
    pub fn links(&self) -> &[Link] {
        &self.links
    }

    /**
     * Borrow all joints in deterministic insertion order.
     */
    pub fn joints(&self) -> &[Joint] {
        &self.joints
    }

    /**
     * Borrow all frames in deterministic insertion order.
     */
    pub fn frames(&self) -> &[Frame] {
        &self.frames
    }

    /**
     * Borrow all actuators in deterministic insertion order.
     */
    pub fn actuators(&self) -> &[Actuator] {
        &self.actuators
    }

    /**
     * Borrow all transmission mounts in deterministic insertion order.
     */
    pub fn transmissions(&self) -> &[TransmissionMount] {
        &self.transmissions
    }

    /**
     * Borrow all constraint mounts in deterministic insertion order.
     */
    pub fn constraints(&self) -> &[ConstraintMount] {
        &self.constraints
    }

    /**
     * Resolve one link identity with model ownership validation.
     */
    pub fn link(&self, id: LinkId) -> Result<&Link, KinematicsError> {
        require_model(self.model, id.model())?;
        self.links
            .get(id.index())
            .ok_or(KinematicsError::InvalidLinkReference)
    }

    /**
     * Resolve one joint identity with model ownership validation.
     */
    pub fn joint(&self, id: JointId) -> Result<&Joint, KinematicsError> {
        require_model(self.model, id.model())?;
        self.joints
            .get(id.index())
            .ok_or(KinematicsError::InvalidJointReference { joint: id })
    }

    /**
     * Resolve one frame identity with model ownership validation.
     */
    pub fn frame(&self, id: FrameId) -> Result<&Frame, KinematicsError> {
        require_model(self.model, id.model())?;
        self.frames
            .get(id.index())
            .ok_or(KinematicsError::InvalidFrameReference)
    }

    /**
     * Resolve one actuator identity with model ownership validation.
     */
    pub fn actuator(&self, id: ActuatorId) -> Result<&Actuator, KinematicsError> {
        require_model(self.model, id.model())?;
        self.actuators
            .get(id.index())
            .ok_or(KinematicsError::InvalidActuatorReference)
    }

    /**
     * Resolve one transmission identity with model ownership validation.
     */
    pub fn transmission(&self, id: TransmissionId) -> Result<&TransmissionMount, KinematicsError> {
        require_model(self.model, id.model())?;
        self.transmissions
            .get(id.index())
            .ok_or(KinematicsError::InvalidTransmission {
                reason: "unknown transmission reference".to_owned(),
            })
    }

    /**
     * Resolve one constraint identity with model ownership validation.
     */
    pub fn constraint(&self, id: ConstraintId) -> Result<&ConstraintMount, KinematicsError> {
        require_model(self.model, id.model())?;
        self.constraints
            .get(id.index())
            .ok_or(KinematicsError::InvalidConstraintReference { constraint: id })
    }

    /**
     * Compile this graph into a shared immutable runtime model.
     */
    pub fn compile(&self) -> Result<crate::compiler::CompiledKinematics, KinematicsError> {
        crate::compiler::KinematicCompiler::new().compile(self)
    }

    /**
     * Validate references, deterministic tree structure, transmission dimensions,
     * coordinate ownership, and non-overlapping transmission writers.
     */
    pub fn validate(&self) -> Result<(), KinematicsError> {
        if self.links.is_empty() {
            return Err(KinematicsError::InvalidGraph {
                reason: "a kinematic graph requires at least one link".to_owned(),
            });
        }
        self.link(self.root)?;
        for frame in &self.frames {
            self.link(frame.link())?;
        }
        let mut parent_joint = vec![None::<JointId>; self.links.len()];
        for joint in &self.joints {
            self.link(joint.parent())?;
            self.link(joint.child())?;
            if joint.parent() == joint.child() {
                return Err(KinematicsError::InvalidTopology {
                    reason: format!("joint {} connects a link to itself", joint.name()),
                });
            }
            if joint.model().position_dimension() != joint.limits().dimension() {
                return Err(KinematicsError::DimensionMismatch {
                    expected: joint.model().position_dimension(),
                    actual: joint.limits().dimension(),
                });
            }
            if joint.topology() == JointTopology::SpanningTree {
                if joint.child() == self.root {
                    return Err(KinematicsError::InvalidRoot {
                        link: joint.child(),
                    });
                }
                let slot = &mut parent_joint[joint.child().index()];
                if slot.is_some() {
                    return Err(KinematicsError::InvalidTopology {
                        reason: format!(
                            "link {} has more than one spanning-tree parent",
                            joint.child().index()
                        ),
                    });
                }
                *slot = Some(joint.id());
            }
        }
        let mut visited = BTreeSet::new();
        let mut frontier = vec![self.root.index()];
        visited.insert(self.root.index());
        while let Some(link_index) = frontier.pop() {
            for joint in &self.joints {
                if joint.topology() == JointTopology::SpanningTree
                    && joint.parent().index() == link_index
                    && visited.insert(joint.child().index())
                {
                    frontier.push(joint.child().index());
                }
            }
        }
        if visited.len() != self.links.len() {
            return Err(KinematicsError::InvalidTopology {
                reason: "spanning tree does not reach every link".to_owned(),
            });
        }
        self.validate_transmissions()?;
        Ok(())
    }

    /**
     * Validate actuator dimensions, target ranges, output dimensions, and
     * non-overlapping writers.
     */
    fn validate_transmissions(&self) -> Result<(), KinematicsError> {
        let mut written = BTreeSet::new();
        for actuator in &self.actuators {
            if actuator.dimension() == 0 {
                return Err(KinematicsError::InvalidTransmission {
                    reason: "actuator dimension must be positive".to_owned(),
                });
            }
            let attached = self
                .transmissions
                .iter()
                .any(|mount| mount.actuator() == actuator.id());
            if !attached {
                return Err(KinematicsError::InvalidTransmission {
                    reason: format!("actuator {} has no transmission", actuator.name()),
                });
            }
        }
        for mount in &self.transmissions {
            self.actuator(mount.actuator())?;
            let actuator = self.actuator(mount.actuator())?;
            let transmission = mount.transmission();
            if transmission.input_dimension() != actuator.dimension() {
                return Err(KinematicsError::DimensionMismatch {
                    expected: actuator.dimension(),
                    actual: transmission.input_dimension(),
                });
            }
            let target_dimension = mount
                .targets()
                .iter()
                .map(|target| target.length())
                .try_fold(0usize, |sum, length| sum.checked_add(length))
                .ok_or(KinematicsError::InvalidTransmission {
                    reason: "transmission target dimension overflowed".to_owned(),
                })?;
            if target_dimension != transmission.output_dimension() {
                return Err(KinematicsError::DimensionMismatch {
                    expected: target_dimension,
                    actual: transmission.output_dimension(),
                });
            }
            for target in mount.targets() {
                let joint = self.joint(target.joint())?;
                let end = target.start() + target.length();
                if end > joint.model().position_dimension() {
                    return Err(KinematicsError::InvalidTransmission {
                        reason: "transmission target exceeds joint coordinate dimension".to_owned(),
                    });
                }
                for coordinate in target.start()..end {
                    if !written.insert((target.joint(), coordinate)) {
                        return Err(KinematicsError::InvalidTransmission {
                            reason: "transmission writers overlap".to_owned(),
                        });
                    }
                }
            }
        }
        Ok(())
    }

    /**
     * Construct a validated immutable graph snapshot.
     */
    pub(crate) fn from_parts(parts: KinematicGraphParts) -> Result<Self, KinematicsError> {
        let graph = Self {
            model: parts.model,
            root: parts.root,
            links: parts.links,
            joints: parts.joints,
            frames: parts.frames,
            actuators: parts.actuators,
            transmissions: parts.transmissions,
            constraints: parts.constraints,
        };
        graph.validate()?;
        Ok(graph)
    }
}

/**
 * Reject identities owned by another model.
 */
pub(crate) fn require_model(
    expected: ModelIdentity,
    actual: ModelIdentity,
) -> Result<(), KinematicsError> {
    if expected == actual {
        Ok(())
    } else {
        Err(KinematicsError::InvalidModelIdentity { expected, actual })
    }
}

/**
 * Validate a nonblank unique name within one entity category.
 */
pub(crate) fn ensure_unique_name<'a>(
    kind: &'static str,
    name: &str,
    existing: impl Iterator<Item = &'a str>,
) -> Result<(), KinematicsError> {
    if name.trim().is_empty() {
        return Err(KinematicsError::InvalidGraph {
            reason: format!("{kind} name must not be blank"),
        });
    }
    if existing.into_iter().any(|existing| existing == name) {
        return Err(KinematicsError::DuplicateName {
            kind,
            name: name.to_owned(),
        });
    }
    Ok(())
}
