use std::sync::Arc;

use boundless_bytecode::Value;
use boundless_primitives::gcode::{MotionContext, MotionContextError};
use boundless_sdk::{DistanceMode, FeedRate, FeedUnit, LinearPath, MotionBlock, Position};
use boundless_vm::{HostError, HostOutcome};

use crate::{Diagnostic, Program};

/// Per-run standard handler state and a single bounded handoff slot.
pub(crate) struct Context {
    pub program: Arc<Program>,
    pub pending: Option<MotionBlock>,
    pub failure: Option<Diagnostic>,
    position: Position,
    mode: DistanceMode,
    feed: Option<FeedRate>,
}

impl Context {
    /**
     * Start a fresh run at the caller's commanded position in absolute mode.
     */
    pub fn new(program: Arc<Program>, position: Position) -> Self {
        Self {
            program,
            position,
            mode: DistanceMode::Absolute,
            feed: None,
            pending: None,
            failure: None,
        }
    }
}

impl MotionContext for Context {
    /**
     * Borrow the previous admitted or pending endpoint.
     */
    fn programmed_position(&self) -> &Position {
        &self.position
    }
    /**
     * Read this run's distance mode.
     */
    fn distance_mode(&self) -> DistanceMode {
        self.mode
    }
    /**
     * Apply a standard G90 or G91 instruction.
     */
    fn set_distance_mode(&mut self, mode: DistanceMode) {
        self.mode = mode;
    }
    /**
     * Interpret F as millimeters per minute on every configured axis.
     */
    fn feed_unit(&self) -> FeedUnit {
        FeedUnit::MillimetersPerMinute
    }
    /**
     * Read this run's modal feed.
     */
    fn feed_rate(&self) -> Option<FeedRate> {
        self.feed
    }
    /**
     * Update this run's modal feed.
     */
    fn set_feed_rate(&mut self, feed: Option<FeedRate>) {
        self.feed = feed;
    }
    /**
     * Stage connected geometry for the streaming planner without generating
     * an independently stopped profile. Commit the endpoint only on success.
     */
    fn submit_linear(
        &mut self,
        target: Position,
        feed: FeedRate,
    ) -> Result<(), MotionContextError> {
        if self.pending.is_some() {
            return Err(MotionContextError::Custom("runtime handoff is full".into()));
        }
        let path = LinearPath::new(self.position.clone(), target.clone())
            .map_err(|error| MotionContextError::Custom(error.to_string()))?;
        self.pending = Some(MotionBlock::new(path, feed));
        self.position = target;
        Ok(())
    }
}

/**
 * Dispatch a pre-resolved instruction through the existing standard handler.
 * A full slot returns WouldBlock before any modal or endpoint mutation; the
 * VM retains the call and its argument, so retry cannot duplicate admission.
 */
pub(crate) fn dispatch(
    context: &mut Context,
    arguments: &[Value],
    _: &mut [Option<Value>],
) -> HostOutcome {
    if context.pending.is_some() {
        return HostOutcome::WouldBlock;
    }
    let program = Arc::clone(&context.program);
    let invocation = match arguments {
        [Value::Integer(index)] => usize::try_from(*index)
            .ok()
            .and_then(|index| program.compiled.invocations().get(index)),
        _ => None,
    };
    let Some(invocation) = invocation else {
        context.failure = Some(Diagnostic::configuration("runtime.invalid_invocation"));
        return HostOutcome::Failed(HostError::new(1));
    };
    let Some(handler) = program
        .dialect
        .instruction(invocation.instruction.selector())
    else {
        context.failure = Some(Diagnostic::at("runtime.missing_handler", invocation.span));
        return HostOutcome::Failed(HostError::new(1));
    };
    match handler.execute(invocation.instruction.arguments(), context) {
        Ok(()) => HostOutcome::Completed,
        Err(error) => {
            let code = match error.code() {
                "boundless.gcode.missing_feed_rate" => "boundless.gcode.missing_feed_rate",
                "boundless.gcode.invalid_feed_rate" => "boundless.gcode.invalid_feed_rate",
                "boundless.gcode.target_resolution" => "boundless.gcode.target_resolution",
                "boundless.gcode.linear_motion_failed" => "boundless.gcode.linear_motion_failed",
                "boundless.gcode.invalid_dwell_time" => "boundless.gcode.invalid_dwell_time",
                "boundless.gcode.dwell_failed" => "boundless.gcode.dwell_failed",
                _ => "boundless.gcode.argument",
            };
            context.failure = Some(Diagnostic::at(code, invocation.span));
            HostOutcome::Failed(HostError::new(1))
        }
    }
}
