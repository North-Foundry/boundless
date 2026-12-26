//! Cooperative execution outside the machine thread.
use boundless_sdk::{executable::*, state::Bindings};
use std::{
    panic::{AssertUnwindSafe, catch_unwind},
    sync::Arc,
    task::{Context, Poll, Waker},
};

/**
 * Drive one instance on the caller's non-cyclic executor. The host supplies
 * coalesced cycle notifications, including cancellation. No proprietary
 * callback runs while waiting for admission or a cooperative resume.
 */
pub fn execute_instruction(
    task: Executable,
    bindings: Bindings,
    host: Arc<dyn ExecutionHost>,
    mut wait: impl FnMut() -> bool,
) -> Result<(), ExecutionError> {
    catch_unwind(AssertUnwindSafe(|| {
        let active = |wait: &mut dyn FnMut() -> bool| loop {
            match host.lifecycle() {
                InstructionLifecycle::Active => return Ok(()),
                InstructionLifecycle::Cancelled => {
                    return Err(ExecutionError("INSTRUCTION_CANCELLED"));
                }
                InstructionLifecycle::Paused => {
                    if !wait() {
                        return Err(ExecutionError("INSTRUCTION_CANCELLED"));
                    }
                }
            }
        };
        active(&mut wait)?;
        let (ctx, key) = ExecutionContext::new(bindings, task.planning(), host.clone());
        let mut future = task.execute(ctx);
        // The cyclic host guarantees a new poll after each active notification,
        // even for futures that don't explicitly arrange a wakeup.
        let mut cx = Context::from_waker(Waker::noop());
        loop {
            active(&mut wait)?;
            if let Poll::Ready(result) = future.as_mut().poll(&mut cx) {
                let token = result?;
                active(&mut wait)?;
                return key
                    .accept(token)
                    .then_some(())
                    .ok_or(ExecutionError("INVALID_COMPLETION"));
            }
            if !wait() {
                return Err(ExecutionError("INSTRUCTION_CANCELLED"));
            }
        }
    }))
    .unwrap_or(Err(ExecutionError("INSTRUCTION_PANIC")))
}
