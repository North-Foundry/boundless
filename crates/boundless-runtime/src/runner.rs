use std::{sync::Arc, time::Duration};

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
    produce(
        &environment,
        None,
        || Ok(single.take()),
        initial,
        limits,
        proceed,
        emit,
    )
}

/// One logical program spanning multiple settled planned runs.
#[derive(Default)]
pub struct PlanningSession {
    owner: Arc<()>,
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
        mut sources: impl Iterator<Item = String>,
        initial: &[f64],
        limits: Limits,
        proceed: impl FnMut() -> bool,
        emit: impl FnMut(&[f64]) -> bool,
    ) -> Result<(), RuntimeError> {
        let environment = self
            .environment
            .get_or_insert_with(|| runtime.inner.clone());
        if !Arc::ptr_eq(environment, &runtime.inner) {
            return Err(crate::Diagnostic::configuration("runtime.session_mismatch").into());
        }
        let selectors = self
            .selectors
            .get_or_insert_with(|| environment.dialect.initial_state().clone());
        produce(
            environment,
            Some((&self.owner, &mut self.modal)),
            || {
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
    session: Option<(&Arc<()>, &mut Option<Modal>)>,
    mut next_program: impl FnMut() -> Result<Option<Arc<Program>>, RuntimeError>,
    initial: &[f64],
    limits: Limits,
    mut proceed: impl FnMut() -> bool,
    mut emit: impl FnMut(&[f64]) -> bool,
) -> Result<(), RuntimeError> {
    let axis_limit = limits.validate()?;
    let position = environment
        .axes
        .position(initial.to_vec())
        .map_err(|_| RuntimeError::InvalidInitialPosition)?;
    let kinematics =
        AxisKinematicLimits::new(environment.axes.clone(), vec![axis_limit; initial.len()])
            .map_err(|_| RuntimeError::InvalidLimits)?;
    let executor =
        MotionExecutor::new(position.clone()).map_err(|_| RuntimeError::InvalidInitialPosition)?;
    let planner = MotionPlanner::new();
    let policy = AdaptiveWindow {
        target_horizon: Duration::from_millis(250),
        commit_horizon: limits.cycle,
    };
    let mut stream = StreamingPlanner::new(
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
    )?;
    let (_run, mut saved) = match session {
        Some((owner, modal)) => (environment.enter(owner)?, Some(modal)),
        None => (environment.start()?, None),
    };
    let mut modal = saved.as_mut().and_then(|state| state.take());
    if let Some(previous) = &mut modal {
        previous.position = position.clone();
    }
    let mut budget = limits.cycle;
    let mut commanded = initial.to_vec();
    let mut instructions = VM_BUDGET;
    // Keep partial cycle time across planner yields and chunk boundaries.
    let mut advance = |stream: &mut StreamingPlanner<'_>| -> Result<bool, RuntimeError> {
        // The previous tick already reclaimed and froze the committed horizon.
        // Service can publish new work only while some blocks are unpublished.
        if stream.len() != stream.published() {
            stream.service()?;
        }
        if stream.is_complete() {
            if budget != limits.cycle {
                emit(&commanded);
            }
            return Ok(false);
        }
        // A budget can consist entirely of modal instructions. Continue bounded
        // generation without inventing motion time while publication is pending.
        if stream.published() == 0 {
            return Ok(true);
        }
        let step = stream.tick_prepared(budget)?;
        if step.outcome() == PreparedOutcome::Faulted {
            return Err(RuntimeError::MotionFault(format!("{:?}", step.fault())));
        }
        let consumed = step.consumed_time();
        budget = step.remaining_time();
        commanded.copy_from_slice(step.commanded_position().as_slice());
        let outcome = step.outcome();
        stream.reclaim();
        if budget.is_zero() || stream.is_complete() {
            if !emit(&commanded) || stream.is_complete() {
                return Ok(false);
            }
            budget = limits.cycle;
        } else if consumed.is_zero() && outcome == PreparedOutcome::Complete && !stream.is_empty() {
            return Err(RuntimeError::NoProgress);
        }
        Ok(true)
    };

    while proceed() {
        let Some(program) = next_program()? else {
            if let Some(state) = saved {
                *state = modal;
            }
            stream.finish()?;
            while advance(&mut stream)? && proceed() {}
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
            // A halt ends only this chunk. Keep filling before publication
            // until the shared VM budget or planner capacity is exhausted.
            if instructions == 0 || stream.remaining_capacity() == 0 {
                instructions = VM_BUDGET;
                if !advance(&mut stream)? {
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
        if stream.remaining_capacity() == 0 || *budget == 0 {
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
