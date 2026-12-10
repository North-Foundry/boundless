use std::collections::BTreeSet;
use std::sync::Arc;

use boundless_math::Transform3;

use super::{
    ConstraintMount, Frame, Joint, JointControl, JointCoordinateTarget, JointSpec, JointTopology,
    KinematicGraph, KinematicGraphParts, Link, SubgraphIdentities, SubgraphMapping,
    TransmissionMount, ensure_unique_name, require_model,
};
use crate::KinematicsError;
use crate::actuators::Actuator;
use crate::constraints::KinematicConstraint;
use crate::identity::{
    ActuatorId, ConstraintId, FrameId, JointId, LinkId, ModelIdentity, TransmissionId,
};
use crate::joints::{JointLimits, JointModel};
use crate::transmissions::{DirectTransmission, Transmission};

/// Mutable construction surface for a mechanical graph.
pub struct KinematicGraphBuilder {
    model: ModelIdentity,
    root: Option<LinkId>,
    links: Vec<Link>,
    joints: Vec<Joint>,
    frames: Vec<Frame>,
    actuators: Vec<Actuator>,
    transmissions: Vec<TransmissionMount>,
    constraints: Vec<ConstraintMount>,
}

impl KinematicGraphBuilder {
    /**
     * Create an empty builder with a fresh model identity.
     */
    pub fn new() -> Self {
        Self {
            model: ModelIdentity::fresh(),
            root: None,
            links: Vec::new(),
            joints: Vec::new(),
            frames: Vec::new(),
            actuators: Vec::new(),
            transmissions: Vec::new(),
            constraints: Vec::new(),
        }
    }

    /**
     * Return the identity shared by all entities added to this builder.
     */
    pub const fn model_identity(&self) -> ModelIdentity {
        self.model
    }

    /**
     * Override the designated root link. The first added link becomes the
     * default root when this method is not called.
     */
    pub fn set_root(&mut self, link: LinkId) -> Result<(), KinematicsError> {
        require_model(self.model, link.model())?;
        if link.index() >= self.links.len() {
            return Err(KinematicsError::InvalidRoot { link });
        }
        self.root = Some(link);
        Ok(())
    }

    /**
     * Add a named rigid link and return its typed identity.
     */
    pub fn add_link(&mut self, name: impl Into<String>) -> Result<LinkId, KinematicsError> {
        let name = name.into();
        ensure_unique_name("link", &name, self.links.iter().map(|link| link.name()))?;
        let id = LinkId::new(self.model, self.links.len())?;
        self.links.push(Link::new(id, name));
        if self.root.is_none() {
            self.root = Some(id);
        }
        Ok(id)
    }

    /**
     * Add a frame rigidly attached to one link.
     */
    pub fn add_frame(
        &mut self,
        link: LinkId,
        name: impl Into<String>,
        placement: Transform3,
    ) -> Result<FrameId, KinematicsError> {
        self.require_link(link)?;
        let name = name.into();
        ensure_unique_name("frame", &name, self.frames.iter().map(|frame| frame.name()))?;
        let id = FrameId::new(self.model, self.frames.len())?;
        self.frames.push(Frame::new(id, name, link, placement));
        Ok(id)
    }

    /**
     * Add a spanning-tree joint with unbounded limits and active control.
     */
    pub fn add_joint<M: JointModel + 'static>(
        &mut self,
        parent: LinkId,
        child: LinkId,
        placement: Transform3,
        model: M,
    ) -> Result<JointId, KinematicsError> {
        let limits = JointLimits::unbounded(model.position_dimension());
        self.add_joint_with_configuration(JointSpec {
            parent,
            child,
            placement,
            model: Arc::new(model),
            limits,
            control: JointControl::Active,
            topology: JointTopology::SpanningTree,
        })
    }

    /**
     * Add a spanning-tree joint with explicit limits and control classification.
     */
    pub fn add_joint_with_limits<M: JointModel + 'static>(
        &mut self,
        parent: LinkId,
        child: LinkId,
        placement: Transform3,
        model: M,
        limits: JointLimits,
        control: JointControl,
    ) -> Result<JointId, KinematicsError> {
        self.add_joint_with_configuration(JointSpec {
            parent,
            child,
            placement,
            model: Arc::new(model),
            limits,
            control,
            topology: JointTopology::SpanningTree,
        })
    }

    /**
     * Add an explicitly represented loop-closure joint. Compilation rejects
     * closed-chain execution until a solver for it exists.
     */
    pub fn add_closure_joint<M: JointModel + 'static>(
        &mut self,
        parent: LinkId,
        child: LinkId,
        placement: Transform3,
        model: M,
    ) -> Result<JointId, KinematicsError> {
        let limits = JointLimits::unbounded(model.position_dimension());
        self.add_joint_with_configuration(JointSpec {
            parent,
            child,
            placement,
            model: Arc::new(model),
            limits,
            control: JointControl::Passive,
            topology: JointTopology::LoopClosure,
        })
    }

    /**
     * Add a joint from a shared model handle with explicit topology metadata.
     */
    pub(crate) fn add_joint_with_configuration(
        &mut self,
        spec: JointSpec,
    ) -> Result<JointId, KinematicsError> {
        self.require_link(spec.parent)?;
        self.require_link(spec.child)?;
        if spec.model.position_dimension() != spec.limits.dimension() {
            return Err(KinematicsError::DimensionMismatch {
                expected: spec.model.position_dimension(),
                actual: spec.limits.dimension(),
            });
        }
        if !spec.limits.is_unbounded() && !spec.model.supports_joint_limits() {
            return Err(KinematicsError::InvalidConfiguration {
                reason: "joint model does not support component box limits".to_owned(),
            });
        }
        let name = format!("joint-{}", self.joints.len());
        ensure_unique_name("joint", &name, self.joints.iter().map(|joint| joint.name()))?;
        let id = JointId::new(self.model, self.joints.len())?;
        self.joints.push(Joint::new(id, name, spec));
        Ok(id)
    }

    /**
     * Add an actuator coordinate vector with a positive dimension.
     */
    pub fn add_actuator(
        &mut self,
        name: impl Into<String>,
        dimension: usize,
    ) -> Result<ActuatorId, KinematicsError> {
        if dimension == 0 {
            return Err(KinematicsError::InvalidTransmission {
                reason: "actuator dimension must be positive".to_owned(),
            });
        }
        let name = name.into();
        ensure_unique_name(
            "actuator",
            &name,
            self.actuators.iter().map(|actuator| actuator.name()),
        )?;
        let id = ActuatorId::new(self.model, self.actuators.len())?;
        self.actuators.push(Actuator::new(id, name, dimension));
        Ok(id)
    }

    /**
     * Add a transmission mapping one actuator into disjoint joint coordinate ranges.
     */
    pub fn add_transmission<T: Transmission + 'static>(
        &mut self,
        actuator: ActuatorId,
        transmission: T,
        targets: impl Into<Vec<JointCoordinateTarget>>,
    ) -> Result<TransmissionId, KinematicsError> {
        self.add_transmission_shared(actuator, Arc::new(transmission), targets)
    }

    /**
     * Add a transmission from a shared implementation handle.
     */
    pub(crate) fn add_transmission_shared(
        &mut self,
        actuator: ActuatorId,
        transmission: Arc<dyn Transmission>,
        targets: impl Into<Vec<JointCoordinateTarget>>,
    ) -> Result<TransmissionId, KinematicsError> {
        self.require_actuator(actuator)?;
        let targets = targets.into();
        if targets.is_empty() {
            return Err(KinematicsError::InvalidTransmission {
                reason: "transmission requires at least one joint target".to_owned(),
            });
        }
        let actuator_dimension = self.actuators[actuator.index()].dimension();
        if transmission.input_dimension() != actuator_dimension {
            return Err(KinematicsError::DimensionMismatch {
                expected: actuator_dimension,
                actual: transmission.input_dimension(),
            });
        }
        let target_dimension = targets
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
        for target in &targets {
            let joint = self.require_joint(target.joint())?;
            if target.start() + target.length() > joint.model().position_dimension() {
                return Err(KinematicsError::InvalidTransmission {
                    reason: "transmission target exceeds joint coordinate dimension".to_owned(),
                });
            }
            for existing in &self.transmissions {
                for existing_target in existing.targets() {
                    if existing_target.joint() == target.joint()
                        && ranges_overlap(existing_target, *target)
                    {
                        return Err(KinematicsError::InvalidTransmission {
                            reason: "transmission writers overlap".to_owned(),
                        });
                    }
                }
            }
        }
        let id = TransmissionId::new(self.model, self.transmissions.len())?;
        self.transmissions.push(TransmissionMount {
            id,
            actuator,
            transmission,
            targets,
        });
        Ok(id)
    }

    /**
     * Add a direct actuator mapping over every position coordinate of one joint.
     */
    pub fn add_direct_transmission(
        &mut self,
        actuator: ActuatorId,
        joint: JointId,
    ) -> Result<TransmissionId, KinematicsError> {
        let dimension = self.require_joint(joint)?.model().position_dimension();
        let target = JointCoordinateTarget::new(joint, 0, dimension)?;
        self.add_transmission(actuator, DirectTransmission::new(dimension)?, vec![target])
    }

    /**
     * Add a named mechanical constraint.
     */
    pub fn add_constraint<C: KinematicConstraint + 'static>(
        &mut self,
        name: impl Into<String>,
        constraint: C,
    ) -> Result<ConstraintId, KinematicsError> {
        let name = name.into();
        ensure_unique_name(
            "constraint",
            &name,
            self.constraints.iter().map(|constraint| constraint.name()),
        )?;
        if constraint.dimension() == 0 {
            return Err(KinematicsError::InvalidGraph {
                reason: "constraint dimension must be positive".to_owned(),
            });
        }
        let id = ConstraintId::new(self.model, self.constraints.len())?;
        self.constraints.push(ConstraintMount {
            id,
            name,
            constraint: Arc::new(constraint),
        });
        Ok(id)
    }

    /**
     * Freeze and validate the constructed graph.
     */
    pub fn build(self) -> Result<KinematicGraph, KinematicsError> {
        let root = self.root.ok_or(KinematicsError::InvalidGraph {
            reason: "an executable graph requires a root link".to_owned(),
        })?;
        KinematicGraph::from_parts(KinematicGraphParts {
            model: self.model,
            root,
            links: self.links,
            joints: self.joints,
            frames: self.frames,
            actuators: self.actuators,
            transmissions: self.transmissions,
            constraints: self.constraints,
        })
    }

    /**
     * Insert a complete subgraph beneath one host link through a fixed
     * placement. Returns the identity mapping used for the insertion. Custom
     * constraints that cannot remap their internal references are rejected
     * before any host state is changed.
     */
    pub fn insert_graph(
        &mut self,
        graph: &KinematicGraph,
        parent: LinkId,
        placement: Transform3,
    ) -> Result<SubgraphMapping, KinematicsError> {
        self.require_link(parent)?;
        graph.validate()?;
        let joint_offset = self.joints.len() + 1;
        let link_mapping = (0..graph.links.len())
            .map(|index| LinkId::new(self.model, self.links.len() + index))
            .collect::<Result<Vec<_>, _>>()?;
        let joint_mapping = (0..graph.joints.len())
            .map(|index| JointId::new(self.model, joint_offset + index))
            .collect::<Result<Vec<_>, _>>()?;
        let frame_mapping = (0..graph.frames.len())
            .map(|index| FrameId::new(self.model, self.frames.len() + index))
            .collect::<Result<Vec<_>, _>>()?;
        let actuator_mapping = (0..graph.actuators.len())
            .map(|index| ActuatorId::new(self.model, self.actuators.len() + index))
            .collect::<Result<Vec<_>, _>>()?;
        let constraint_mapping = (0..graph.constraints.len())
            .map(|index| ConstraintId::new(self.model, self.constraints.len() + index))
            .collect::<Result<Vec<_>, _>>()?;
        let transmission_mapping = (0..graph.transmissions.len())
            .map(|index| TransmissionId::new(self.model, self.transmissions.len() + index))
            .collect::<Result<Vec<_>, _>>()?;
        let mapping = SubgraphMapping::new(
            graph.model,
            self.model,
            SubgraphIdentities {
                links: link_mapping.clone(),
                joints: joint_mapping.clone(),
                frames: frame_mapping.clone(),
                actuators: actuator_mapping.clone(),
                constraints: constraint_mapping.clone(),
                transmissions: transmission_mapping.clone(),
            },
        );

        let mut link_names = Vec::with_capacity(graph.links.len());
        let mut used_links = self
            .links
            .iter()
            .map(|link| link.name().to_owned())
            .collect::<BTreeSet<_>>();
        for link in &graph.links {
            let name = unique_composed_name(link.name(), &mut used_links, "link");
            link_names.push(name);
        }
        let mut frame_names = Vec::with_capacity(graph.frames.len());
        let mut used_frames = self
            .frames
            .iter()
            .map(|frame| frame.name().to_owned())
            .collect::<BTreeSet<_>>();
        for frame in &graph.frames {
            let name = unique_composed_name(frame.name(), &mut used_frames, "frame");
            frame_names.push(name);
        }
        let mut joint_names = Vec::with_capacity(graph.joints.len());
        let mut used_joints = self
            .joints
            .iter()
            .map(|joint| joint.name().to_owned())
            .collect::<BTreeSet<_>>();
        for joint in &graph.joints {
            let name = unique_composed_name(joint.name(), &mut used_joints, "joint");
            joint_names.push(name);
        }
        let mut actuator_names = Vec::with_capacity(graph.actuators.len());
        let mut used_actuators = self
            .actuators
            .iter()
            .map(|actuator| actuator.name().to_owned())
            .collect::<BTreeSet<_>>();
        for actuator in &graph.actuators {
            let name = unique_composed_name(actuator.name(), &mut used_actuators, "actuator");
            actuator_names.push(name);
        }
        let mut constraint_names = Vec::with_capacity(graph.constraints.len());
        let mut used_constraints = self
            .constraints
            .iter()
            .map(|constraint| constraint.name().to_owned())
            .collect::<BTreeSet<_>>();
        for constraint in &graph.constraints {
            let name = unique_composed_name(constraint.name(), &mut used_constraints, "constraint");
            constraint_names.push(name);
        }

        let remapped_constraints = graph
            .constraints
            .iter()
            .map(|mount| mount.constraint().remap_identities(&mapping))
            .collect::<Result<Vec<_>, _>>()?;

        for (id, name) in link_mapping.iter().zip(link_names) {
            self.links.push(Link::new(*id, name));
        }
        let subgraph_root = graph.root();
        self.add_joint_with_configuration(JointSpec {
            parent,
            child: mapping.link(subgraph_root)?,
            placement,
            model: Arc::new(crate::joints::FixedJoint),
            limits: JointLimits::unbounded(0),
            control: JointControl::Passive,
            topology: JointTopology::SpanningTree,
        })?;
        for ((joint, id), name) in graph.joints.iter().zip(&joint_mapping).zip(joint_names) {
            self.joints.push(Joint::new(
                *id,
                name,
                JointSpec {
                    parent: mapping.link(joint.parent())?,
                    child: mapping.link(joint.child())?,
                    placement: joint.placement(),
                    model: joint.shared_model(),
                    limits: joint.limits().clone(),
                    control: joint.control(),
                    topology: joint.topology(),
                },
            ));
        }
        for ((frame, id), name) in graph.frames.iter().zip(&frame_mapping).zip(frame_names) {
            self.frames.push(Frame::new(
                *id,
                name,
                mapping.link(frame.link())?,
                frame.placement(),
            ));
        }
        for ((actuator, id), name) in graph
            .actuators
            .iter()
            .zip(&actuator_mapping)
            .zip(actuator_names)
        {
            self.actuators
                .push(Actuator::new(*id, name, actuator.dimension()));
        }
        for (mount, id) in graph.transmissions.iter().zip(&transmission_mapping) {
            let targets = mount
                .targets()
                .iter()
                .map(|target| {
                    JointCoordinateTarget::new(
                        mapping.joint(target.joint())?,
                        target.start(),
                        target.length(),
                    )
                })
                .collect::<Result<Vec<_>, KinematicsError>>()?;
            self.transmissions.push(TransmissionMount {
                id: *id,
                actuator: mapping.actuator(mount.actuator())?,
                transmission: mount.shared_transmission(),
                targets,
            });
        }
        for ((mount, name), constraint) in graph
            .constraints
            .iter()
            .zip(constraint_names)
            .zip(remapped_constraints)
        {
            let id = mapping.constraint(mount.id())?;
            self.constraints.push(ConstraintMount {
                id,
                name,
                constraint,
            });
        }
        Ok(mapping)
    }

    /**
     * Resolve a host link identity.
     */
    fn require_link(&self, link: LinkId) -> Result<&Link, KinematicsError> {
        require_model(self.model, link.model())?;
        self.links
            .get(link.index())
            .ok_or(KinematicsError::InvalidLinkReference)
    }

    /**
     * Resolve a host joint identity.
     */
    fn require_joint(&self, joint: JointId) -> Result<&Joint, KinematicsError> {
        require_model(self.model, joint.model())?;
        self.joints
            .get(joint.index())
            .ok_or(KinematicsError::InvalidJointReference { joint })
    }

    /**
     * Resolve a host actuator identity.
     */
    fn require_actuator(&self, actuator: ActuatorId) -> Result<&Actuator, KinematicsError> {
        require_model(self.model, actuator.model())?;
        self.actuators
            .get(actuator.index())
            .ok_or(KinematicsError::InvalidActuatorReference)
    }
}

impl Default for KinematicGraphBuilder {
    /**
     * Create an empty builder.
     */
    fn default() -> Self {
        Self::new()
    }
}

/**
 * Report whether two selected coordinate ranges overlap.
 */
fn ranges_overlap(left: &JointCoordinateTarget, right: JointCoordinateTarget) -> bool {
    left.start() < right.start() + right.length() && right.start() < left.start() + left.length()
}

/**
 * Generate a deterministic unique name for an inserted entity.
 */
fn unique_composed_name(original: &str, used: &mut BTreeSet<String>, kind: &'static str) -> String {
    let mut suffix = 1usize;
    loop {
        let candidate = format!("{original}#{kind}{suffix}");
        if used.insert(candidate.clone()) {
            return candidate;
        }
        suffix += 1;
    }
}
