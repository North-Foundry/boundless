//! Validation, deterministic traversal, and immutable runtime compilation.

mod compiled;

use std::sync::Arc;

pub use compiled::{
    CompiledConstraint, CompiledFrame, CompiledJoint, CompiledKinematics, CompiledTransmission,
};

use crate::KinematicsError;
use crate::graph::{JointTopology, KinematicGraph};

use self::compiled::CompiledInner;

/// Stateless graph compiler producing shared immutable runtime models.
#[derive(Clone, Copy, Debug, Default)]
pub struct KinematicCompiler;

impl KinematicCompiler {
    /**
     * Create a compiler.
     */
    pub const fn new() -> Self {
        Self
    }

    /**
     * Validate and compile one graph. Closed-chain execution is rejected
     * explicitly; the underlying graph may still represent closure connections
     * for future solvers.
     */
    pub fn compile(&self, graph: &KinematicGraph) -> Result<CompiledKinematics, KinematicsError> {
        graph.validate()?;
        if graph
            .joints()
            .iter()
            .any(|joint| joint.topology() == JointTopology::LoopClosure)
        {
            return Err(KinematicsError::UnsupportedTopology {
                reason: "closed-chain execution is not implemented; remove loop-closure joints from the executable tree".to_owned(),
            });
        }
        let link_count = graph.links().len();
        let joint_count = graph.joints().len();
        let mut children = vec![Vec::<usize>::new(); link_count];
        for (joint_index, joint) in graph.joints().iter().enumerate() {
            children[joint.parent().index()].push(joint_index);
        }
        let mut traversal = Vec::with_capacity(joint_count);
        let mut visited_links = vec![false; link_count];
        let mut visited_joints = vec![false; joint_count];
        let mut frontier = vec![graph.root().index()];
        visited_links[graph.root().index()] = true;
        while let Some(link_index) = frontier.pop() {
            for joint_index in &children[link_index] {
                if visited_joints[*joint_index] {
                    return Err(KinematicsError::InvalidTopology {
                        reason: "joint is reachable more than once during traversal".to_owned(),
                    });
                }
                visited_joints[*joint_index] = true;
                let child = graph.joints()[*joint_index].child().index();
                if visited_links[child] {
                    return Err(KinematicsError::InvalidTopology {
                        reason: "spanning-tree traversal encounters a cycle".to_owned(),
                    });
                }
                visited_links[child] = true;
                traversal.push(*joint_index);
                frontier.push(child);
            }
        }
        if traversal.len() != joint_count {
            return Err(KinematicsError::InvalidTopology {
                reason: "not every joint belongs to the executable spanning tree".to_owned(),
            });
        }

        let mut position_ranges = vec![0usize..0usize; joint_count];
        let mut tangent_ranges = vec![0usize..0usize; joint_count];
        let mut position_dimension = 0usize;
        let mut tangent_dimension = 0usize;
        let mut tangent_kinds = Vec::new();
        let mut tangent_owners = Vec::new();
        for joint_index in &traversal {
            let model = graph.joints()[*joint_index].model();
            let position_end = position_dimension
                .checked_add(model.position_dimension())
                .ok_or_else(|| KinematicsError::InvalidGraph {
                    reason: "position dimension overflowed".to_owned(),
                })?;
            let tangent_end = tangent_dimension
                .checked_add(model.tangent_dimension())
                .ok_or_else(|| KinematicsError::InvalidGraph {
                    reason: "tangent dimension overflowed".to_owned(),
                })?;
            position_ranges[*joint_index] = position_dimension..position_end;
            tangent_ranges[*joint_index] = tangent_dimension..tangent_end;
            for tangent_index in 0..model.tangent_dimension() {
                tangent_kinds.push(model.tangent_kind(tangent_index));
                tangent_owners.push(*joint_index);
            }
            position_dimension = position_end;
            tangent_dimension = tangent_end;
        }

        let link_ids = graph
            .links()
            .iter()
            .map(|link| link.id())
            .collect::<Vec<_>>();
        let link_names = graph
            .links()
            .iter()
            .map(|link| link.name().to_owned())
            .collect::<Vec<_>>();
        let joints = graph
            .joints()
            .iter()
            .enumerate()
            .map(|(index, joint)| {
                CompiledJoint::from_joint(
                    joint,
                    joint.parent().index(),
                    joint.child().index(),
                    position_ranges[index].clone(),
                    tangent_ranges[index].clone(),
                )
            })
            .collect::<Vec<_>>();
        let frames = graph
            .frames()
            .iter()
            .map(|frame| {
                CompiledFrame::new(
                    frame.id(),
                    frame.name().to_owned(),
                    frame.link().index(),
                    frame.placement(),
                )
            })
            .collect::<Vec<_>>();
        let transmissions = graph
            .transmissions()
            .iter()
            .map(|mount| {
                let mut target_indices = Vec::new();
                for target in mount.targets() {
                    let start = position_ranges[target.joint().index()].start + target.start();
                    target_indices.extend(start..start + target.length());
                }
                CompiledTransmission::new(
                    mount.id(),
                    mount.actuator().index(),
                    mount.shared_transmission(),
                    target_indices,
                )
            })
            .collect::<Vec<_>>();
        let actuators = graph.actuators().to_vec();

        let inner = CompiledInner {
            model: graph.model_identity(),
            root: graph.root(),
            links: link_ids,
            link_names,
            joints,
            traversal,
            frames,
            actuators,
            transmissions,
            constraints: Vec::new(),
            position_dimension,
            tangent_dimension,
            tangent_kinds,
            tangent_owners,
            constraint_dimension: 0,
        };
        let base = CompiledKinematics::from_inner(Arc::new(inner));
        let mut constraint_dimension = 0usize;
        let mut constraint_entries = Vec::with_capacity(graph.constraints().len());
        for mount in graph.constraints() {
            mount.constraint().validate(&base)?;
            constraint_dimension = constraint_dimension
                .checked_add(mount.constraint().dimension())
                .ok_or_else(|| KinematicsError::InvalidGraph {
                    reason: "constraint dimension overflowed".to_owned(),
                })?;
            constraint_entries.push(CompiledConstraint::new(
                mount.id(),
                mount.name().to_owned(),
                mount.shared_constraint(),
                mount.constraint().dimension(),
            ));
        }
        let mut inner =
            Arc::try_unwrap(base.inner).map_err(|_| KinematicsError::NumericalFailure {
                reason: "compiled model was unexpectedly shared during construction".to_owned(),
            })?;
        inner.constraints = constraint_entries;
        inner.constraint_dimension = constraint_dimension;
        Ok(CompiledKinematics::from_inner(Arc::new(inner)))
    }
}
