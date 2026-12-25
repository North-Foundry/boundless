use std::{sync::Arc, time::Duration};

use boundless_primitives::{AdaptiveWindow, ForwardBackwardLookAhead, SCurveMotionLaw};
use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, ExecutionCapacities, MotionExecutor, MotionPlanner,
    PreparedOutcome, StreamingConfig, StreamingPlanner,
};
use boundless_vm::{LinkedVirtualMachine, StopReason, VmConfig};

use crate::{Program, RuntimeError, context::Context};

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
    mut proceed: impl FnMut() -> bool,
    mut emit: impl FnMut(&[f64]) -> bool,
) -> Result<(), RuntimeError> {
    let axis_limit = limits.validate()?;
    let position = program
        .axes
        .position(initial.to_vec())
        .map_err(|_| RuntimeError::InvalidInitialPosition)?;
    let kinematics =
        AxisKinematicLimits::new(program.axes.clone(), vec![axis_limit; initial.len()])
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
    let mut vm = program.linked.virtual_machine(VmConfig {
        max_stack_depth: 1,
        max_locals: 0,
    })?;
    let _run = program.environment.start()?;
    let mut context = Context::new(Arc::clone(&program), position)?;
    let mut finished = false;
    let mut budget = limits.cycle;
    let mut commanded = initial.to_vec();
    loop {
        if !proceed() {
            return Ok(());
        }
        if !finished {
            finished = fill_window(&mut vm, &mut context, &mut stream)?;
            if finished {
                stream.finish()?;
            }
        }
        // The previous tick already reclaimed and froze the committed horizon.
        // Service can publish new work only while some blocks are unpublished.
        if stream.len() != stream.published() {
            stream.service()?;
        }
        if stream.is_complete() {
            if budget != limits.cycle {
                emit(&commanded);
            }
            return Ok(());
        }
        // A budget can consist entirely of modal instructions. Continue bounded
        // generation without inventing motion time while publication is pending.
        if stream.published() == 0 {
            continue;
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
                return Ok(());
            }
            budget = limits.cycle;
        } else if consumed.is_zero() && outcome == PreparedOutcome::Complete && !stream.is_empty() {
            return Err(RuntimeError::NoProgress);
        }
    }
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
) -> Result<bool, RuntimeError> {
    let mut budget = VM_BUDGET;
    loop {
        context.admit(|block| {
            stream.push(block)?;
            Ok(())
        })?;
        if stream.remaining_capacity() == 0 || budget == 0 {
            return Ok(false);
        }
        let outcome = match vm.run(budget, context) {
            Ok(outcome) => outcome,
            Err(error) => {
                return Err(context
                    .failure
                    .take()
                    .map_or_else(|| RuntimeError::Vm(error), RuntimeError::Diagnostic));
            }
        };
        budget -= outcome.executed_instructions;
        if outcome.reason == StopReason::Halted {
            context.admit(|block| {
                stream.push(block)?;
                Ok(())
            })?;
            return Ok(true);
        }
    }
}
