//! Generic mechanical kinematics workloads.

use std::hint::black_box;

use boundless_kinematics::compiler::CompiledKinematics;
use boundless_kinematics::graph::{KinematicGraph, KinematicGraphBuilder};
use boundless_kinematics::jacobian::{
    FiniteDifferenceSteps, JacobianWorkspace, numerical_jacobian,
};
use boundless_kinematics::joints::RevoluteJoint;
use boundless_kinematics::models::{BedSlinger, CartesianXYZCHead, CartesianXYZCTable};
use boundless_kinematics::runtime::{KinematicConfiguration, KinematicRuntime};
use boundless_kinematics::tasks::{KinematicTask, RelativePositionTask};
use boundless_kinematics::{DenseMatrix, Scalar, Tolerance, Transform3, Vector3};

use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkRegistry, BenchmarkWorkload,
    PreparedWorkload, WorkloadDescriptor, WorkloadDetails, WorkloadSettings,
};

/// Reference machine family used by a benchmark instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ModelKind {
    BedSlinger,
    CartesianXYZCHead,
    CartesianXYZCTable,
}

impl ModelKind {
    /**
     * Return the stable identifier segment for this machine family.
     */
    fn identifier(self) -> &'static str {
        match self {
            Self::BedSlinger => "bed_slinger",
            Self::CartesianXYZCHead => "rotary_head",
            Self::CartesianXYZCTable => "rotary_table",
        }
    }

    /**
     * Return a human-readable machine family name.
     */
    fn title(self) -> &'static str {
        match self {
            Self::BedSlinger => "bed-slinger printer",
            Self::CartesianXYZCHead => "rotary-head XYZC configuration",
            Self::CartesianXYZCTable => "rotary-table XYZC configuration",
        }
    }

    /**
     * Build one complete reference fixture outside a timed section.
     */
    fn fixture(self) -> Result<Fixture, BenchmarkError> {
        Ok(match self {
            Self::BedSlinger => {
                Fixture::BedSlinger(BedSlinger::builder().build().map_err(kinematics_error)?)
            }
            Self::CartesianXYZCHead => Fixture::CartesianXYZCHead(
                CartesianXYZCHead::builder()
                    .build()
                    .map_err(kinematics_error)?,
            ),
            Self::CartesianXYZCTable => Fixture::CartesianXYZCTable(
                CartesianXYZCTable::builder()
                    .build()
                    .map_err(kinematics_error)?,
            ),
        })
    }
}

/** One reference model with its original typed identities. */
enum Fixture {
    BedSlinger(BedSlinger),
    CartesianXYZCHead(CartesianXYZCHead),
    CartesianXYZCTable(CartesianXYZCTable),
}

impl Fixture {
    /**
     * Borrow the original mechanical graph.
     */
    fn graph(&self) -> &KinematicGraph {
        match self {
            Self::BedSlinger(model) => model.graph(),
            Self::CartesianXYZCHead(model) => model.graph(),
            Self::CartesianXYZCTable(model) => model.graph(),
        }
    }

    /**
     * Build a deterministic nontrivial configuration for this fixture.
     */
    fn configuration(
        &self,
        compiled: &CompiledKinematics,
    ) -> Result<KinematicConfiguration, BenchmarkError> {
        let mut configuration = compiled.neutral_configuration().map_err(kinematics_error)?;
        match self {
            Self::BedSlinger(model) => {
                configuration
                    .set_joint(model.joints().x, &[100.0])
                    .map_err(kinematics_error)?;
                configuration
                    .set_joint(model.joints().y, &[-80.0])
                    .map_err(kinematics_error)?;
                configuration
                    .set_joint(model.joints().z, &[20.0])
                    .map_err(kinematics_error)?;
            }
            Self::CartesianXYZCHead(model) => {
                let joints = model.joints();
                configuration
                    .set_joint(joints.x, &[100.0])
                    .map_err(kinematics_error)?;
                configuration
                    .set_joint(joints.y, &[20.0])
                    .map_err(kinematics_error)?;
                configuration
                    .set_joint(joints.z, &[50.0])
                    .map_err(kinematics_error)?;
                configuration
                    .set_joint(joints.c, &[std::f64::consts::FRAC_PI_2])
                    .map_err(kinematics_error)?;
            }
            Self::CartesianXYZCTable(model) => {
                let joints = model.joints();
                configuration
                    .set_joint(joints.x, &[100.0])
                    .map_err(kinematics_error)?;
                configuration
                    .set_joint(joints.y, &[20.0])
                    .map_err(kinematics_error)?;
                configuration
                    .set_joint(joints.z, &[50.0])
                    .map_err(kinematics_error)?;
                configuration
                    .set_joint(joints.c, &[std::f64::consts::FRAC_PI_2])
                    .map_err(kinematics_error)?;
            }
        }
        Ok(configuration)
    }

    /**
     * Return the reference and target frame identities.
     */
    fn frames(
        &self,
    ) -> (
        boundless_kinematics::identity::FrameId,
        boundless_kinematics::identity::FrameId,
    ) {
        match self {
            Self::BedSlinger(model) => (model.frames().build_plate, model.frames().nozzle_tcp),
            Self::CartesianXYZCHead(model) => (model.frames().workpiece, model.frames().tool_tcp),
            Self::CartesianXYZCTable(model) => (model.frames().workpiece, model.frames().tool_tcp),
        }
    }
}

/// Graph compilation workload.
pub struct CompileWorkload {
    descriptor: WorkloadDescriptor,
    kind: ModelKind,
}

impl CompileWorkload {
    /**
     * Create a compile workload descriptor for one reference machine.
     */
    pub fn new(kind: ModelKind) -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                format!("kinematics.compile.{}", kind.identifier()),
                1,
                format!("Compile {}", kind.title()),
                "Measures validation and compilation of a reference mechanical graph.",
                BenchmarkCategory::Kinematics,
                Vec::new(),
            ),
            kind,
        }
    }
}

impl BenchmarkWorkload for CompileWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        let fixture = self.kind.fixture()?;
        let graph = fixture.graph().clone();
        let compiled = graph.compile().map_err(kinematics_error)?;
        Ok(Box::new(PreparedCompile {
            graph,
            expected_position: compiled.position_dimension(),
            expected_tangent: compiled.tangent_dimension(),
        }))
    }
}

struct PreparedCompile {
    graph: KinematicGraph,
    expected_position: usize,
    expected_tangent: usize,
}

impl PreparedWorkload for PreparedCompile {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        black_box(self.graph.compile().map_err(kinematics_error)?);
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let compiled = self.graph.compile().map_err(kinematics_error)?;
        if compiled.position_dimension() != self.expected_position
            || compiled.tangent_dimension() != self.expected_tangent
        {
            return Err(BenchmarkError::new("compiled dimensions changed"));
        }
        Ok(())
    }
}

/// Forward-evaluation workload.
pub struct ForwardWorkload {
    descriptor: WorkloadDescriptor,
    kind: ModelKind,
}

impl ForwardWorkload {
    /**
     * Create a forward-evaluation workload for one reference machine.
     */
    pub fn new(kind: ModelKind) -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                format!("kinematics.forward.{}", kind.identifier()),
                1,
                format!("Forward evaluation for {}", kind.title()),
                "Measures allocation-sensitive forward evaluation with nontrivial joint coordinates.",
                BenchmarkCategory::Kinematics,
                Vec::new(),
            ),
            kind,
        }
    }
}

impl BenchmarkWorkload for ForwardWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        let fixture = self.kind.fixture()?;
        let compiled = fixture.graph().compile().map_err(kinematics_error)?;
        let configuration = fixture.configuration(&compiled)?;
        let (reference, target) = fixture.frames();
        let mut runtime = compiled.create_runtime().map_err(kinematics_error)?;
        runtime.evaluate(&configuration).map_err(kinematics_error)?;
        let expected = runtime
            .relative_transform(reference, target)
            .map_err(kinematics_error)?;
        Ok(Box::new(PreparedForward {
            runtime,
            configuration,
            reference,
            target,
            expected,
        }))
    }
}

struct PreparedForward {
    runtime: KinematicRuntime,
    configuration: KinematicConfiguration,
    reference: boundless_kinematics::identity::FrameId,
    target: boundless_kinematics::identity::FrameId,
    expected: Transform3,
}

impl PreparedWorkload for PreparedForward {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        self.runtime
            .evaluate(&self.configuration)
            .map_err(kinematics_error)?;
        black_box(self.runtime.evaluated());
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        if !self.runtime.evaluated() {
            return Err(BenchmarkError::new("runtime is not evaluated"));
        }
        let actual = self
            .runtime
            .relative_transform(self.reference, self.target)
            .map_err(kinematics_error)?;
        if !actual.approximately_equals(
            &self.expected,
            Tolerance::new(1e-9, 1e-9).map_err(math_error)?,
            1e-10,
        ) {
            return Err(BenchmarkError::new(
                "forward frame transform changed between evaluations",
            ));
        }
        Ok(())
    }
}

/// Relative-frame transformation workload.
pub struct RelativeTransformWorkload {
    descriptor: WorkloadDescriptor,
}

impl RelativeTransformWorkload {
    /**
     * Create the relative-frame workload.
     */
    pub fn new() -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                "kinematics.relative_transform",
                1,
                "Relative frame transformation",
                "Measures the transform between two moving bed-slinger frames.",
                BenchmarkCategory::Kinematics,
                Vec::new(),
            ),
        }
    }
}

impl BenchmarkWorkload for RelativeTransformWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        let fixture = ModelKind::BedSlinger.fixture()?;
        let compiled = fixture.graph().compile().map_err(kinematics_error)?;
        let configuration = fixture.configuration(&compiled)?;
        let (reference, target) = fixture.frames();
        let mut runtime = compiled.create_runtime().map_err(kinematics_error)?;
        runtime.evaluate(&configuration).map_err(kinematics_error)?;
        let expected = runtime
            .relative_transform(reference, target)
            .map_err(kinematics_error)?;
        Ok(Box::new(PreparedRelativeTransform {
            runtime,
            reference,
            target,
            expected,
        }))
    }
}

struct PreparedRelativeTransform {
    runtime: KinematicRuntime,
    reference: boundless_kinematics::identity::FrameId,
    target: boundless_kinematics::identity::FrameId,
    expected: Transform3,
}

impl PreparedWorkload for PreparedRelativeTransform {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        black_box(
            self.runtime
                .relative_transform(self.reference, self.target)
                .map_err(kinematics_error)?,
        );
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let actual = self
            .runtime
            .relative_transform(self.reference, self.target)
            .map_err(kinematics_error)?;
        if actual.approximately_equals(
            &self.expected,
            Tolerance::new(1e-9, 1e-9).map_err(math_error)?,
            1e-10,
        ) {
            Ok(())
        } else {
            Err(BenchmarkError::new("relative transform changed"))
        }
    }
}

/// Numerical Jacobian workload over the bed-slinger graph.
pub struct JacobianWorkload {
    descriptor: WorkloadDescriptor,
}

impl JacobianWorkload {
    /**
     * Create the numerical Jacobian workload.
     */
    pub fn new() -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                "kinematics.jacobian",
                1,
                "Numerical Jacobian",
                "Measures central finite-difference differentiation of a relative position task.",
                BenchmarkCategory::Kinematics,
                Vec::new(),
            ),
        }
    }
}

impl BenchmarkWorkload for JacobianWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        let fixture = ModelKind::BedSlinger.fixture()?;
        let compiled = fixture.graph().compile().map_err(kinematics_error)?;
        let configuration = fixture.configuration(&compiled)?;
        let (reference, target) = fixture.frames();
        let task: Box<dyn KinematicTask> = Box::new(RelativePositionTask::new(
            reference,
            target,
            Vector3::zero(),
        ));
        let active = compiled.active_tangent_indices();
        let workspace = JacobianWorkspace::new(compiled.clone(), 3).map_err(kinematics_error)?;
        let jacobian = DenseMatrix::zeros(3, active.len()).map_err(math_error)?;
        Ok(Box::new(PreparedJacobian {
            compiled,
            configuration,
            task,
            active,
            workspace,
            jacobian,
        }))
    }
}

struct PreparedJacobian {
    compiled: CompiledKinematics,
    configuration: KinematicConfiguration,
    task: Box<dyn KinematicTask>,
    active: Vec<usize>,
    workspace: JacobianWorkspace,
    jacobian: DenseMatrix,
}

impl PreparedWorkload for PreparedJacobian {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        numerical_jacobian(
            &self.compiled,
            self.task.as_ref(),
            &self.configuration,
            &self.active,
            FiniteDifferenceSteps::defaults(),
            &mut self.workspace,
            &mut self.jacobian,
        )
        .map_err(kinematics_error)?;
        black_box(self.jacobian.values());
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.jacobian.values().iter().all(|value| value.is_finite()) {
            Ok(())
        } else {
            Err(BenchmarkError::new("Jacobian contains non-finite values"))
        }
    }

    fn details(&self) -> Option<WorkloadDetails> {
        Some(WorkloadDetails {
            note: Some(format!(
                "matrix={}x{}",
                self.jacobian.rows(),
                self.jacobian.columns()
            )),
            ..WorkloadDetails::default()
        })
    }
}

/// Serial-chain forward evaluation workload.
pub struct SerialChainWorkload {
    descriptor: WorkloadDescriptor,
    length: usize,
}

impl SerialChainWorkload {
    /**
     * Create a serial-chain workload with the requested joint count.
     */
    pub fn new(length: usize) -> Self {
        Self {
            descriptor: WorkloadDescriptor::new(
                format!("kinematics.forward.serial_chain_{length}"),
                1,
                format!("{length}-joint serial chain"),
                "Measures forward evaluation scaling over a synthetic revolute chain.",
                BenchmarkCategory::Kinematics,
                Vec::new(),
            ),
            length,
        }
    }
}

impl BenchmarkWorkload for SerialChainWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        &self.descriptor
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor.parameters)?;
        let (compiled, configuration, target_frame) = serial_fixture(self.length)?;
        let mut runtime = compiled.create_runtime().map_err(kinematics_error)?;
        runtime.evaluate(&configuration).map_err(kinematics_error)?;
        let expected = runtime
            .frame_transform(target_frame)
            .map_err(kinematics_error)?;
        Ok(Box::new(PreparedSerialChain {
            runtime,
            configuration,
            target_frame,
            expected,
        }))
    }
}

struct PreparedSerialChain {
    runtime: KinematicRuntime,
    configuration: KinematicConfiguration,
    target_frame: boundless_kinematics::identity::FrameId,
    expected: Transform3,
}

impl PreparedWorkload for PreparedSerialChain {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        self.runtime
            .evaluate(&self.configuration)
            .map_err(kinematics_error)?;
        black_box(self.runtime.evaluated());
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let actual = self
            .runtime
            .frame_transform(self.target_frame)
            .map_err(kinematics_error)?;
        if actual.approximately_equals(
            &self.expected,
            Tolerance::new(1e-8, 1e-8).map_err(math_error)?,
            1e-10,
        ) {
            Ok(())
        } else {
            Err(BenchmarkError::new("serial-chain transform changed"))
        }
    }
}

/** Build one deterministic serial revolute-chain fixture. */
fn serial_fixture(
    length: usize,
) -> Result<
    (
        CompiledKinematics,
        KinematicConfiguration,
        boundless_kinematics::identity::FrameId,
    ),
    BenchmarkError,
> {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder
        .add_link("benchmark-chain-base")
        .map_err(kinematics_error)?;
    let mut parent = base;
    let mut joints = Vec::with_capacity(length);
    let axes = [Vector3::unit_z(), Vector3::unit_y(), Vector3::unit_x()];
    for index in 0..length {
        let link = builder
            .add_link(format!("benchmark-chain-{index}"))
            .map_err(kinematics_error)?;
        let placement = Transform3::from_translation(0.1, 0.02, 0.03).map_err(math_error)?;
        let joint = builder
            .add_joint(
                parent,
                link,
                placement,
                RevoluteJoint::new(axes[index % axes.len()]).map_err(kinematics_error)?,
            )
            .map_err(kinematics_error)?;
        joints.push(joint);
        parent = link;
    }
    let target = builder
        .add_frame(
            parent,
            "benchmark-chain-tcp",
            Transform3::from_translation(0.1, 0.0, 0.0).map_err(math_error)?,
        )
        .map_err(kinematics_error)?;
    let compiled = builder
        .build()
        .map_err(kinematics_error)?
        .compile()
        .map_err(kinematics_error)?;
    let mut configuration = compiled.neutral_configuration().map_err(kinematics_error)?;
    for (index, joint) in joints.iter().enumerate() {
        configuration
            .set_joint(*joint, &[0.05 * (index as Scalar + 1.0)])
            .map_err(kinematics_error)?;
    }
    Ok((compiled, configuration, target))
}

/** Convert a kinematic error into the benchmark error surface. */
fn kinematics_error(error: boundless_kinematics::KinematicsError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/** Convert a fixed-size math error into the benchmark error surface. */
fn math_error(error: boundless_kinematics::MathError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register kinematic workloads.
 */
pub fn register(registry: &mut BenchmarkRegistry) -> Result<(), crate::registry::RegistryError> {
    for kind in [
        ModelKind::BedSlinger,
        ModelKind::CartesianXYZCHead,
        ModelKind::CartesianXYZCTable,
    ] {
        registry.register(CompileWorkload::new(kind))?;
        registry.register(ForwardWorkload::new(kind))?;
    }
    registry.register(RelativeTransformWorkload::new())?;
    registry.register(JacobianWorkload::new())?;
    for length in [6, 12, 32] {
        registry.register(SerialChainWorkload::new(length))?;
    }
    Ok(())
}
