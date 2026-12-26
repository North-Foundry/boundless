use boundless_sdk::{Executable, state::Bindings};
use std::{
    sync::{Arc, Weak},
    time::Duration,
};

use boundless_primitives::{AdaptiveWindow, ForwardBackwardLookAhead, SCurveMotionLaw};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, ExecutionCapacities, MotionExecutor, MotionPlanner,
    PreparedOutcome, StreamingConfig, StreamingPlanner,
};
use boundless_vm::{LinkedVirtualMachine, StopReason, VmConfig};

use crate::{
    Program, Runtime, RuntimeError,
    context::{Context, Modal},
    setup::Environment,
};
use boundless_gcode::ModalState;

const WINDOW_CAPACITY: usize = 32;
const VM_BUDGET: usize = 128;

/// Common per-axis limits in mm/s, mm/s², and mm/s³, plus a logical cycle.
/// Acceleration is also used as the deceleration magnitude.
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// Maximum velocity per axis in mm/s.
    pub velocity: f64,
    /// Maximum acceleration and deceleration magnitude per axis in mm/s².
    pub acceleration: f64,
    /// Maximum jerk magnitude per axis in mm/s³.
    pub jerk: f64,
    /// Logical time between full command samples.
    pub cycle: Duration,
}

impl Limits {
    /**
     * Create a stationary single-axis reference using the same per-axis
     * bounds as the planner. Reject invalid limits and non-finite origins.
     */
    pub fn online_motion(self, position: f64) -> Result<crate::OnlineMotion, RuntimeError> {
        crate::OnlineMotion::new(position, self.validate()?)
            .map_err(|_| RuntimeError::InvalidInitialPosition)
    }

    /**
     * Validate caller inputs before allocating a VM or emitting any commands.
     */
    fn validate(self) -> Result<AxisKinematicLimit, RuntimeError> {
        if self.cycle.is_zero() {
            return Err(RuntimeError::InvalidLimits);
        }
        AxisKinematicLimit::new(
            Some(self.velocity),
            Some(self.acceleration),
            Some(self.acceleration),
            Some(self.jerk),
        )
        .map_err(|_| RuntimeError::InvalidLimits)
    }
}

/**
 * Produce interpolated commands synchronously on the caller's non-real-time
 * producer thread. No sleeping or hardware I/O occurs here. Each callback is
 * one logical cycle; capacity yields and source generation never add samples.
 * The last callback contains the exact endpoint, even for a partial last cycle.
 * No initial sample is emitted. Empty/modal-only programs emit no samples.
 *
 * Returning false cancels immediately and returns Ok, dropping all remaining
 * generation and planning state. A blocking callback supplies backpressure.
 * Pause/resume and controlled physical stop belong to the consumer's time
 * scaling and transport. Normal return means producer drain, not hardware
 * completion: the consumer must also drain its queue and complete motion.
 * The callback borrows positions in the axis order passed to compilation.
 *
 * # Errors
 *
 * Returns an error for invalid inputs or for a failure in instruction
 * preparation, planning, or motion execution.
 */
pub fn run(
    program: Arc<Program>,
    initial: &[f64],
    limits: Limits,
    emit: impl FnMut(&[f64]) -> bool,
) -> Result<(), RuntimeError> {
    run_controlled(program, initial, limits, || true, emit)
}

/**
 * Check the producer gate between bounded VM/planning rounds, including
 * modal-only input. The gate can wait on a feed hold or cancel by returning
 * false. The gate can be checked more than once per emitted command. Run this
 * blocking producer apart from the hardware exchange. See [`run`] for callback
 * and error semantics.
 */
pub fn run_controlled(
    program: Arc<Program>,
    initial: &[f64],
    limits: Limits,
    proceed: impl FnMut() -> bool,
    emit: impl FnMut(&[f64]) -> bool,
) -> Result<(), RuntimeError> {
    let environment = program.environment.clone();
    // Keep the admitted program alive through the final planner drain.
    let mut single = Some(program.clone());
    points_result(produce(
        &environment,
        &mut PlanningSession::new(),
        |_| Ok(single.take()),
        initial,
        limits,
        proceed,
        point_only(emit),
    ))
}

/// A borrowed command sample or an owned task at an exact stop.
pub enum OrderedEvent<'a> {
    /// One cycle or the final partial cycle before a stop.
    Point(&'a [f64]),
    /// An execution boundary. For Barrier, return only after settlement and
    /// completion, replacing the position with the new measured origin.
    /// For Continue, enqueue the task and return with the same position.
    Instruction {
        /// Work owned by the execution host.
        task: Executable,
        /// Only this selector's linked capabilities.
        bindings: Bindings,
        /// Programmed endpoint in machine axis order.
        position: &'a mut [f64],
        /// Reserved session for the barrier's own planned requests.
        session: &'a mut PlanningSession,
    },
}

/** Adapt legacy point consumers, preserving successful cancellation. */
fn point_only(
    mut emit: impl FnMut(&[f64]) -> bool,
) -> impl FnMut(OrderedEvent<'_>) -> Result<(), &'static str> {
    move |event| match event {
        OrderedEvent::Point(point) if emit(point) => Ok(()),
        OrderedEvent::Point(_) => Err("runtime.cancelled"),
        OrderedEvent::Instruction { .. } => Err("runtime.execution_host_required"),
    }
}

/** Only point-only adapters issue the internal cancellation code. */
fn points_result(result: Result<(), RuntimeError>) -> Result<(), RuntimeError> {
    match result {
        Err(RuntimeError::Diagnostic(error))
            if error.code == "runtime.cancelled" && error.line == 0 =>
        {
            Ok(())
        }
        result => result,
    }
}

/// One logical program spanning multiple settled planned runs.
#[derive(Default)]
pub struct PlanningSession {
    owner: Arc<()>,
    reservation: Option<Weak<()>>,
    environment: Option<Arc<Environment>>,
    selectors: Option<ModalState>,
    modal: Option<Modal>,
}

impl PlanningSession {
    /** Start with the dialect defaults on the first planned source. */
    pub fn new() -> Self {
        Self::default()
    }

    /**
     * Stream complete G-code chunks through one lookahead window. Each chunk
     * is parsed and linked on demand, with diagnostics local to that chunk.
     * Exhaustion drains motion. Resume after settlement with the new measured
     * origin and the same runtime. Program values remain reserved until drop.
     * Discard the session after cancellation or failure. See [run_controlled]
     * for gate, backpressure and error semantics.
     */
    pub fn run(
        &mut self,
        runtime: &Runtime,
        sources: impl Iterator<Item = String>,
        initial: &[f64],
        limits: Limits,
        proceed: impl FnMut() -> bool,
        emit: impl FnMut(&[f64]) -> bool,
    ) -> Result<(), RuntimeError> {
        points_result(self.run_ordered(
            runtime,
            sources,
            initial,
            limits,
            proceed,
            point_only(emit),
        ))
    }

    /**
     * Drain each motion span to rest before yielding an instruction. The callback
     * controls backpressure and returns a diagnostic code on failure. A blocked
     * callback retains the current VM and prevents further preparation.
     */
    pub fn run_ordered(
        &mut self,
        runtime: &Runtime,
        mut sources: impl Iterator<Item = String>,
        initial: &[f64],
        limits: Limits,
        proceed: impl FnMut() -> bool,
        emit: impl FnMut(OrderedEvent<'_>) -> Result<(), &'static str>,
    ) -> Result<(), RuntimeError> {
        let environment = self
            .environment
            .get_or_insert_with(|| runtime.inner.clone());
        if !Arc::ptr_eq(environment, &runtime.inner) {
            return Err(crate::Diagnostic::configuration("runtime.session_mismatch").into());
        }
        produce(
            &runtime.inner,
            self,
            |selectors| {
                sources
                    .next()
                    .map(|source| {
                        runtime
                            .compile_chunk(&source, selectors)
                            .map(Arc::new)
                            .map_err(RuntimeError::from)
                    })
                    .transpose()
            },
            initial,
            limits,
            proceed,
            emit,
        )
    }
}

/** Share VM admission, lookahead and cycle accounting with linked programs. */
fn produce(
    environment: &Environment,
    session: &mut PlanningSession,
    mut next_program: impl FnMut(&mut ModalState) -> Result<Option<Arc<Program>>, RuntimeError>,
    initial: &[f64],
    limits: Limits,
    mut proceed: impl FnMut() -> bool,
    mut emit: impl FnMut(OrderedEvent<'_>) -> Result<(), &'static str>,
) -> Result<(), RuntimeError> {
    let axis_limit = limits.validate()?;
    let position = environment
        .axes
        .position(initial.to_vec())
        .map_err(|_| RuntimeError::InvalidInitialPosition)?;
    let kinematics =
        AxisKinematicLimits::new(environment.axes.clone(), vec![axis_limit; initial.len()])
            .map_err(|_| RuntimeError::InvalidLimits)?;
    let planner = MotionPlanner::new();
    let policy = AdaptiveWindow {
        target_horizon: Duration::from_millis(250),
        commit_horizon: limits.cycle,
    };
    let new_stream = |origin| {
        let executor =
            MotionExecutor::new(origin).map_err(|_| RuntimeError::InvalidInitialPosition)?;
        Ok::<_, RuntimeError>(StreamingPlanner::new(
            executor,
            &planner,
            &kinematics,
            &SCurveMotionLaw,
            &ForwardBackwardLookAhead,
            &policy,
            StreamingConfig {
                capacity: WINDOW_CAPACITY,
                certification: true,
                execution: ExecutionCapacities {
                    events: 5,
                    proposals: 1,
                    retirements: 1,
                    transitions: 1,
                    velocity: false,
                },
            },
        )?)
    };
    let mut stream = new_stream(position.clone())?;
    // A nested motion borrows the active outer guard for the callback only.
    let _run = match &session.reservation {
        Some(token) => {
            token.upgrade().ok_or(RuntimeError::Busy)?;
            None
        }
        None => environment.enter(&session.owner)?,
    };
    let selectors = session
        .selectors
        .get_or_insert_with(|| environment.dialect.initial_state().clone());
    let mut modal = session.modal.take();
    if let Some(previous) = &mut modal {
        previous.position = position.clone();
    }
    let mut budget = limits.cycle;
    let mut commanded = initial.to_vec();
    let mut instructions = VM_BUDGET;
    // Keep partial cycle time across planner yields and chunk boundaries.
    let mut advance = |stream: &mut StreamingPlanner<'_>,
                       budget: &mut Duration,
                       emit: &mut dyn FnMut(OrderedEvent<'_>) -> Result<(), &'static str>|
     -> Result<bool, RuntimeError> {
        // The previous tick already reclaimed and froze the committed horizon.
        // Service can publish new work only while some blocks are unpublished.
        if stream.len() != stream.published() {
            stream.service()?;
        }
        if stream.is_complete() {
            if *budget != limits.cycle {
                emit(OrderedEvent::Point(&commanded)).map_err(crate::Diagnostic::configuration)?;
            }
            return Ok(false);
        }
        // A budget can consist entirely of modal instructions. Continue bounded
        // generation without inventing motion time while publication is pending.
        if stream.published() == 0 {
            return Ok(true);
        }
        let step = stream.tick_prepared(*budget)?;
        if step.outcome() == PreparedOutcome::Faulted {
            return Err(RuntimeError::MotionFault(format!("{:?}", step.fault())));
        }
        let consumed = step.consumed_time();
        *budget = step.remaining_time();
        commanded.copy_from_slice(step.commanded_position().as_slice());
        let outcome = step.outcome();
        stream.reclaim();
        if budget.is_zero() || stream.is_complete() {
            emit(OrderedEvent::Point(&commanded)).map_err(crate::Diagnostic::configuration)?;
            if stream.is_complete() {
                return Ok(false);
            }
            *budget = limits.cycle;
        } else if consumed.is_zero() && outcome == PreparedOutcome::Complete && !stream.is_empty() {
            return Err(RuntimeError::NoProgress);
        }
        Ok(true)
    };

    while proceed() {
        let Some(program) = next_program(selectors)? else {
            session.modal = modal;
            stream.finish()?;
            while advance(&mut stream, &mut budget, &mut emit)? && proceed() {}
            return Ok(());
        };
        let mut vm = program.linked.virtual_machine(VmConfig {
            max_stack_depth: 1,
            max_locals: 0,
        })?;
        let mut context = match modal {
            Some(previous) => Context::resume(program.clone(), previous),
            None => Context::new(program.clone(), position.clone())?,
        };
        loop {
            let halted = fill_window(&mut vm, &mut context, &mut stream, &mut instructions)?;
            if let Some((task, bindings, span)) = context.deferred.take() {
                stream.finish()?;
                while advance(&mut stream, &mut budget, &mut emit)? {
                    if !proceed() {
                        return Ok(());
                    }
                }
                if !proceed() {
                    return Ok(());
                }
                let reservation = Arc::new(());
                let mut nested = PlanningSession {
                    environment: Some(program.environment.clone()),
                    reservation: Some(Arc::downgrade(&reservation)),
                    modal: Some(context.modal.clone()),
                    ..Default::default()
                };
                let continuing = task.planning() == boundless_sdk::PlanningPolicy::Continue;
                let mut endpoint = context.modal.position.as_slice().to_vec();
                emit(OrderedEvent::Instruction {
                    task,
                    bindings,
                    position: &mut endpoint,
                    session: &mut nested,
                })
                .map_err(|code| crate::Diagnostic::at(code, span))?;
                if continuing && endpoint != context.modal.position.as_slice() {
                    return Err(crate::Diagnostic::at("runtime.continue_position", span).into());
                }
                context.modal.position = environment
                    .axes
                    .position(endpoint)
                    .map_err(|_| RuntimeError::InvalidInitialPosition)?;
                stream = new_stream(context.modal.position.clone())?;
                budget = limits.cycle;
                instructions = VM_BUDGET;
            }
            // A halt ends only this chunk. Keep filling before publication
            // until the shared VM budget or planner capacity is exhausted.
            if instructions == 0 || stream.remaining_capacity() == 0 {
                instructions = VM_BUDGET;
                if !advance(&mut stream, &mut budget, &mut emit)? {
                    return Ok(());
                }
            }
            if halted {
                modal = Some(context.modal);
                break;
            }
            if !proceed() {
                return Ok(());
            }
        }
    }
    Ok(())
}

/**
 * Move each accepted handoff into the bounded planner exactly once, sharing
 * one instruction budget across retries. A host blocked on the handoff is
 * retried only after the pending operation has been successfully admitted.
 */
fn fill_window(
    vm: &mut LinkedVirtualMachine<'_, Context>,
    context: &mut Context,
    stream: &mut StreamingPlanner<'_>,
    budget: &mut usize,
) -> Result<bool, RuntimeError> {
    loop {
        context.admit(|block| {
            stream.push(block)?;
            Ok(())
        })?;
        if context.deferred.is_some() || stream.remaining_capacity() == 0 || *budget == 0 {
            return Ok(false);
        }
        let outcome = match vm.run(*budget, context) {
            Ok(outcome) => outcome,
            Err(error) => {
                return Err(context
                    .failure
                    .take()
                    .map_or_else(|| RuntimeError::Vm(error), RuntimeError::Diagnostic));
            }
        };
        *budget -= outcome.executed_instructions;
        if outcome.reason == StopReason::Halted {
            context.admit(|block| {
                stream.push(block)?;
                Ok(())
            })?;
            return Ok(true);
        }
    }
}
