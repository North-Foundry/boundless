use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::joints::{JointCoordinate, JointLimits, JointModel, PrismaticJoint};
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver, SolutionStatus,
    SolverSettings, SolverWorkspace,
};
use boundless_kinematics::tasks::{JointCoordinateTask, PositionTask};
use boundless_kinematics::{KinematicsError, Scalar, Transform3, Vector3};

/** A joint that validates coordinates but always fails transform evaluation. */
struct BrokenJoint;

impl JointModel for BrokenJoint {
    fn position_dimension(&self) -> usize {
        1
    }

    fn tangent_dimension(&self) -> usize {
        1
    }

    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        output[0] = 0.0;
        Ok(())
    }

    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError> {
        if configuration.len() == 1 && configuration[0].is_finite() {
            Ok(())
        } else {
            Err(KinematicsError::InvalidConfiguration {
                reason: "broken joint coordinate".to_owned(),
            })
        }
    }

    fn transform(&self, _configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        Err(KinematicsError::NumericalFailure {
            reason: "intentional transform failure".to_owned(),
        })
    }

    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        output[0] = configuration[0] + increment[0];
        Ok(())
    }

    fn difference(
        &self,
        from: &[Scalar],
        to: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        output[0] = to[0] - from[0];
        Ok(())
    }
}

/** A joint that succeeds at neutral and fails for coordinates at or above one. */
struct SelectivelyBrokenJoint;

impl JointModel for SelectivelyBrokenJoint {
    fn position_dimension(&self) -> usize {
        1
    }

    fn tangent_dimension(&self) -> usize {
        1
    }

    fn neutral(&self, output: &mut [Scalar]) -> Result<(), KinematicsError> {
        output[0] = 0.0;
        Ok(())
    }

    fn validate(&self, configuration: &[Scalar]) -> Result<(), KinematicsError> {
        if configuration.len() == 1 && configuration[0].is_finite() {
            Ok(())
        } else {
            Err(KinematicsError::InvalidConfiguration {
                reason: "selected joint coordinate".to_owned(),
            })
        }
    }

    fn transform(&self, configuration: &[Scalar]) -> Result<Transform3, KinematicsError> {
        self.validate(configuration)?;
        if configuration[0] >= 1.0 {
            return Err(KinematicsError::NumericalFailure {
                reason: "selective transform failure".to_owned(),
            });
        }
        Transform3::from_translation(configuration[0], 0.0, 0.0).map_err(Into::into)
    }

    fn integrate(
        &self,
        configuration: &[Scalar],
        increment: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        output[0] = configuration[0] + increment[0];
        Ok(())
    }

    fn difference(
        &self,
        from: &[Scalar],
        to: &[Scalar],
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        output[0] = to[0] - from[0];
        Ok(())
    }
}

#[test]
fn failed_runtime_evaluation_invalidates_the_workspace() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    let joint = builder
        .add_joint(base, slide, Transform3::identity(), SelectivelyBrokenJoint)
        .expect("joint");
    let frame = builder
        .add_frame(slide, "frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut runtime = compiled.create_runtime().expect("runtime");
    let neutral = compiled.neutral_configuration().expect("neutral");
    runtime.evaluate(&neutral).expect("first evaluation");
    assert!(runtime.evaluated());
    let mut broken = neutral.clone();
    broken.set_joint(joint, &[2.0]).expect("set");
    assert!(runtime.evaluate(&broken).is_err());
    assert!(!runtime.evaluated());
    assert!(matches!(
        runtime.frame_transform(frame),
        Err(KinematicsError::UnevaluatedRuntime)
    ));
}

#[test]
fn iteration_limit_is_reported_distinctly() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let frame = builder
        .add_frame(slide, "frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(frame, Vector3::new(10.0, 0.0, 0.0).expect("target"));
    let settings = SolverSettings {
        max_iterations: 1,
        max_linear_step: 0.5,
        ..SolverSettings::default()
    };
    let problem = KinematicProblem::new(compiled.clone(), task, seed)
        .expect("problem")
        .with_settings(settings)
        .expect("settings");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    assert!(matches!(
        DampedLeastSquares::new().solve(&problem, &mut workspace, &mut solution),
        Err(KinematicsError::SolverIterationLimit { iterations: 1, .. })
    ));
    assert_eq!(solution.status(), SolutionStatus::IterationLimit);
    assert!(solution.configuration().is_none());
}

#[test]
fn task_transform_failure_is_not_reported_as_unreachable() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    builder
        .add_joint(base, slide, Transform3::identity(), BrokenJoint)
        .expect("joint");
    let frame = builder
        .add_frame(slide, "frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(frame, Vector3::new(1.0, 0.0, 0.0).expect("target"));
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    let result = DampedLeastSquares::new().solve(&problem, &mut workspace, &mut solution);
    assert!(matches!(
        result,
        Err(KinematicsError::NumericalFailure { .. })
    ));
    assert_eq!(solution.status(), SolutionStatus::NumericalFailure);
}

#[test]
fn invalid_target_and_cross_model_seed_are_rejected() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    let joint = builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    assert!(matches!(
        JointCoordinateTask::new(JointCoordinate::new(joint, 0), f64::NAN),
        Err(KinematicsError::InvalidTask { .. })
    ));

    let mut other_builder = KinematicGraphBuilder::new();
    other_builder.add_link("other").expect("other");
    let other = other_builder
        .build()
        .expect("other graph")
        .compile()
        .expect("compile");
    let foreign_seed = other.neutral_configuration().expect("foreign neutral");
    let task = JointCoordinateTask::new(JointCoordinate::new(joint, 0), 0.0).expect("task");
    assert!(matches!(
        KinematicProblem::new(compiled, task, foreign_seed),
        Err(KinematicsError::InvalidModelIdentity { .. })
    ));
}

#[test]
fn no_valid_finite_difference_perturbation_reports_numerical_failure() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    builder
        .add_joint_with_limits(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
            JointLimits::new(vec![(Some(0.0), Some(0.0))]).expect("limits"),
            boundless_kinematics::graph::JointControl::Active,
        )
        .expect("joint");
    let frame = builder
        .add_frame(slide, "frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(frame, Vector3::new(1.0, 0.0, 0.0).expect("target"));
    let problem = KinematicProblem::new(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    let result = DampedLeastSquares::new().solve(&problem, &mut workspace, &mut solution);
    assert!(matches!(
        result,
        Err(KinematicsError::NumericalFailure { .. })
    ));
    assert_eq!(solution.status(), SolutionStatus::NumericalFailure);
}

#[test]
fn infeasible_bounded_steps_report_joint_limit_failure() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    builder
        .add_joint_with_limits(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
            JointLimits::new(vec![(Some(0.0), Some(0.1))]).expect("limits"),
            boundless_kinematics::graph::JointControl::Active,
        )
        .expect("joint");
    let frame = builder
        .add_frame(slide, "frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("neutral");
    let task = PositionTask::new(frame, Vector3::new(1.0, 0.0, 0.0).expect("target"));
    let settings = SolverSettings {
        max_backtracking_steps: 1,
        max_linear_step: 1.0,
        ..SolverSettings::default()
    };
    let problem = KinematicProblem::new(compiled.clone(), task, seed)
        .expect("problem")
        .with_settings(settings)
        .expect("settings");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut solution = KinematicSolution::invalid();
    assert!(matches!(
        DampedLeastSquares::new().solve(&problem, &mut workspace, &mut solution),
        Err(KinematicsError::JointLimitViolation { .. })
    ));
    assert_eq!(solution.status(), SolutionStatus::JointLimitFailure);
}
