use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use boundless_kinematics::compiler::CompiledKinematics;
use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::joints::RevoluteJoint;
use boundless_kinematics::models::{BedSlinger, CartesianXYZCHead, CartesianXYZCTable};
use boundless_kinematics::runtime::KinematicConfiguration;
use boundless_kinematics::solvers::{
    DampedLeastSquares, HouseholderQR, KinematicProblem, KinematicSolution, KinematicSolver,
    LeastSquaresSolver, NormalEquationsCholesky, SolutionStatus, SolverWorkspace, SvdLeastSquares,
};
use boundless_kinematics::tasks::{KinematicTask, PositionTask};
use boundless_kinematics::{Scalar, Transform3, Vector3};

/// Thread-local-style counting allocator used only by this integration test.
struct CountingAllocator;

static ENABLED: AtomicBool = AtomicBool::new(false);
static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
static DEALLOCATIONS: AtomicUsize = AtomicUsize::new(0);
static ALLOCATED_BYTES: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if ENABLED.load(Ordering::Relaxed) {
            ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
        }
        unsafe { System.alloc(layout) }
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        if ENABLED.load(Ordering::Relaxed) {
            ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
        }
        unsafe { System.alloc_zeroed(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        if ENABLED.load(Ordering::Relaxed) {
            DEALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        }
        unsafe { System.dealloc(pointer, layout) }
    }

    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        if ENABLED.load(Ordering::Relaxed) {
            ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
            ALLOCATED_BYTES.fetch_add(size, Ordering::Relaxed);
        }
        unsafe { System.realloc(pointer, layout, size) }
    }
}

#[global_allocator]
static GLOBAL_ALLOCATOR: CountingAllocator = CountingAllocator;

/** Allocation activity observed while one closure ran. */
#[derive(Debug, PartialEq, Eq)]
struct Activity {
    allocations: usize,
    deallocations: usize,
    bytes: usize,
}

/** Run one closure with allocation counting enabled and reset counters after. */
fn measure<T>(operation: impl FnOnce() -> T) -> (T, Activity) {
    ENABLED.store(false, Ordering::SeqCst);
    ALLOCATIONS.store(0, Ordering::SeqCst);
    DEALLOCATIONS.store(0, Ordering::SeqCst);
    ALLOCATED_BYTES.store(0, Ordering::SeqCst);
    ENABLED.store(true, Ordering::SeqCst);
    let value = operation();
    ENABLED.store(false, Ordering::SeqCst);
    let activity = Activity {
        allocations: ALLOCATIONS.load(Ordering::SeqCst),
        deallocations: DEALLOCATIONS.load(Ordering::SeqCst),
        bytes: ALLOCATED_BYTES.load(Ordering::SeqCst),
    };
    (value, activity)
}

/** Assert the prepared path performed no heap activity. */
fn assert_allocation_free(label: &str, activity: Activity) {
    assert_eq!(
        activity,
        Activity {
            allocations: 0,
            deallocations: 0,
            bytes: 0
        },
        "{label} allocated"
    );
}

/** Build a small six-revolute chain and its TCP. */
fn serial_chain() -> (CompiledKinematics, boundless_kinematics::identity::FrameId) {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("allocation-base").expect("base");
    let mut parent = base;
    let axes = [Vector3::unit_z(), Vector3::unit_y(), Vector3::unit_x()];
    for index in 0..6 {
        let link = builder
            .add_link(format!("allocation-link-{index}"))
            .expect("link");
        builder
            .add_joint(
                parent,
                link,
                Transform3::from_translation(12.0, 2.0, 3.0).expect("placement"),
                RevoluteJoint::new(axes[index % axes.len()]).expect("joint"),
            )
            .expect("joint");
        parent = link;
    }
    let tcp = builder
        .add_frame(
            parent,
            "allocation-tcp",
            Transform3::from_translation(10.0, 0.0, 0.0).expect("tcp"),
        )
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    (compiled, tcp)
}

/** Build one problem and a structurally compatible second target. */
fn problem_pair(
    compiled: &CompiledKinematics,
    first: Arc<dyn KinematicTask>,
) -> (
    KinematicProblem,
    Arc<dyn KinematicTask>,
    KinematicConfiguration,
) {
    let neutral = compiled.neutral_configuration().expect("neutral");
    let mut alternate_seed = neutral.clone();
    let mut coordinates = alternate_seed.coordinates().to_vec();
    for (index, coordinate) in coordinates.iter_mut().enumerate() {
        *coordinate += 0.01 * (index as Scalar + 1.0);
    }
    alternate_seed =
        KinematicConfiguration::from_coordinates(compiled, coordinates).expect("alternate seed");
    let problem =
        KinematicProblem::new_shared(compiled.clone(), first.clone(), neutral).expect("problem");
    (problem, first, alternate_seed)
}

/** Exercise prepared solving, seed updates and target replacement for one case. */
fn exercise(
    label: &str,
    compiled: CompiledKinematics,
    first: Arc<dyn KinematicTask>,
    second: Arc<dyn KinematicTask>,
    solver: &dyn LeastSquaresSolver,
) -> usize {
    let (mut problem, first_handle, alternate_seed) = problem_pair(&compiled, first);
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut output = KinematicSolution::invalid();
    DampedLeastSquares::from_linear_solver(solver)
        .prepare(&problem, &mut workspace, &mut output)
        .expect("prepare");
    // Keep the first task alive so replacing the handle does not deallocate.
    let _first_task = first_handle;

    let ((result, status), activity) = measure(|| {
        let result = DampedLeastSquares::from_linear_solver(solver).solve_into(
            &problem,
            &mut workspace,
            &mut output,
        );
        (result, output.status())
    });
    result.expect("prepared solve");
    assert_eq!(status, SolutionStatus::Converged, "{label}");
    black_box(output.configuration().expect("configuration"));
    assert_allocation_free(&format!("{label} prepared solve"), activity);
    let iterations = output.iterations();

    let ((), activity) = measure(|| {
        problem.set_seed(&alternate_seed).expect("seed update");
    });
    assert_allocation_free(&format!("{label} seed update"), activity);

    let (result, activity) = measure(|| {
        DampedLeastSquares::from_linear_solver(solver).solve_into(
            &problem,
            &mut workspace,
            &mut output,
        )
    });
    result.expect("seed-updated solve");
    assert_eq!(output.status(), SolutionStatus::Converged, "{label} seed");
    assert_allocation_free(&format!("{label} seed-updated solve"), activity);

    let ((), activity) = measure(|| {
        problem
            .set_task_shared(second.clone())
            .expect("target update");
    });
    assert_allocation_free(&format!("{label} target update"), activity);

    let (result, activity) = measure(|| {
        DampedLeastSquares::from_linear_solver(solver).solve_into(
            &problem,
            &mut workspace,
            &mut output,
        )
    });
    // The replacement task is already validated; a solve under the updated
    // target must still converge.
    result.expect("target-updated solve");
    assert_eq!(output.status(), SolutionStatus::Converged, "{label} target");
    assert_allocation_free(&format!("{label} target-updated solve"), activity);
    iterations
}

/** Verify zero heap activity for prepared first-party configurations. */
#[test]
fn prepared_inverse_execution_is_allocation_free() {
    let solvers: Vec<(&str, Box<dyn LeastSquaresSolver>)> = vec![
        ("cholesky", Box::new(NormalEquationsCholesky::new())),
        ("qr", Box::new(HouseholderQR::new())),
        ("svd", Box::new(SvdLeastSquares::new())),
    ];

    let head = CartesianXYZCHead::builder()
        .with_tool_placement(Transform3::from_translation(8.0, 0.0, 0.0).expect("tool"))
        .build()
        .expect("head");
    let head_compiled = head.compile().expect("head compile");
    let head_target = Vector3::new(80.0, 40.0, 20.0).expect("target");
    let head_second = Vector3::new(60.0, 55.0, 25.0).expect("second target");
    let head_first_task: Arc<dyn KinematicTask> =
        Arc::new(head.task(head_target, 0.6).expect("head task"));
    let head_second_task: Arc<dyn KinematicTask> =
        Arc::new(head.task(head_second, 0.9).expect("head second task"));

    let table = CartesianXYZCTable::builder()
        .with_workpiece_placement(Transform3::from_translation(0.0, 4.0, 0.0).expect("workpiece"))
        .build()
        .expect("table");
    let table_compiled = table.compile().expect("table compile");
    let table_target = Vector3::new(70.0, 35.0, 18.0).expect("target");
    let table_second = Vector3::new(55.0, 50.0, 22.0).expect("second target");
    let table_first_task: Arc<dyn KinematicTask> =
        Arc::new(table.task(table_target, 0.4).expect("table task"));
    let table_second_task: Arc<dyn KinematicTask> =
        Arc::new(table.task(table_second, 0.8).expect("table second task"));

    let bed = BedSlinger::builder().build().expect("bed slinger");
    let bed_compiled = bed.compile().expect("bed compile");
    let bed_first_task: Arc<dyn KinematicTask> =
        Arc::new(bed.position_task(Vector3::new(50.0, 70.0, 10.0).expect("target")));
    let bed_second_task: Arc<dyn KinematicTask> =
        Arc::new(bed.position_task(Vector3::new(30.0, 40.0, 8.0).expect("second target")));

    let (chain_compiled, tcp) = serial_chain();
    let mut reference = chain_compiled.neutral_configuration().expect("neutral");
    for (index, joint) in chain_compiled.joints().iter().enumerate() {
        reference
            .set_joint(joint.id(), &[0.12 * (index as Scalar + 1.0)])
            .expect("angle");
    }
    let mut runtime = chain_compiled.create_runtime().expect("runtime");
    runtime.evaluate(&reference).expect("evaluate");
    let chain_target = runtime.frame_transform(tcp).expect("frame").translation();
    let mut second_reference = chain_compiled.neutral_configuration().expect("neutral");
    for (index, joint) in chain_compiled.joints().iter().enumerate() {
        second_reference
            .set_joint(joint.id(), &[-0.1 * (index as Scalar + 1.0)])
            .expect("angle");
    }
    runtime
        .evaluate(&second_reference)
        .expect("evaluate second");
    let chain_second = runtime.frame_transform(tcp).expect("frame").translation();
    let chain_first_task: Arc<dyn KinematicTask> = Arc::new(PositionTask::new(tcp, chain_target));
    let chain_second_task: Arc<dyn KinematicTask> = Arc::new(PositionTask::new(tcp, chain_second));

    let mut maximum_iterations = 0;
    for (solver_name, solver) in &solvers {
        maximum_iterations = maximum_iterations.max(exercise(
            &format!("head {solver_name}"),
            head_compiled.clone(),
            head_first_task.clone(),
            head_second_task.clone(),
            solver.as_ref(),
        ));
        maximum_iterations = maximum_iterations.max(exercise(
            &format!("table {solver_name}"),
            table_compiled.clone(),
            table_first_task.clone(),
            table_second_task.clone(),
            solver.as_ref(),
        ));
        maximum_iterations = maximum_iterations.max(exercise(
            &format!("bed {solver_name}"),
            bed_compiled.clone(),
            bed_first_task.clone(),
            bed_second_task.clone(),
            solver.as_ref(),
        ));
        maximum_iterations = maximum_iterations.max(exercise(
            &format!("chain {solver_name}"),
            chain_compiled.clone(),
            chain_first_task.clone(),
            chain_second_task.clone(),
            solver.as_ref(),
        ));
    }
    assert!(
        maximum_iterations > 1,
        "the allocation fixture must exercise multi-iteration targets"
    );
}
