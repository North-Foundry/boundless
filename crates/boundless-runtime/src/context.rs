//! One isolated draft per VM host invocation.

use boundless_bytecode::Value;
use boundless_gcode::{InstructionError, SourceSpan};
use boundless_sdk::{
    DistanceMode, Executable, ExecutableInstruction, FeedRate, FeedUnit, LinearPath, MotionBlock,
    Position,
    motion_context::{MotionContext, MotionContextError},
    state::{AuthorizedTransaction, Bindings, Error, StateLifetime},
};
use boundless_vm::{HostError, HostOutcome};
use serde::Serialize;
use std::sync::Arc;

use crate::{Diagnostic, Program, RuntimeError, setup::HandlerBindings};

#[derive(Clone)]
pub(crate) struct Modal {
    pub position: Position,
    pub mode: DistanceMode,
    pub feed: Option<FeedRate>,
}

/// The runtime lends a fresh draft to one handler. Reads return committed
/// values, including after a write to the same path. Only the runtime can
/// commit, and a rejected access invalidates the entire invocation.
///
/// ```compile_fail
/// fn bypass(ctx: &mut boundless_runtime::InstructionContext) {
///     ctx.bindings.transaction().commit().unwrap();
/// }
/// ```
pub struct InstructionContext {
    modal: Modal,
    motion: Option<MotionBlock>,
    bindings: Option<Bindings>,
    executable: bool,
    task: Option<Executable>,
    changes: Option<AuthorizedTransaction>,
    failure: Option<InstructionError>,
}

impl InstructionContext {
    /**
     * Initial modal selection has no state or movement authority.
     */
    fn draft(modal: &Modal, bindings: Option<&HandlerBindings>) -> Self {
        Self {
            modal: modal.clone(),
            bindings: bindings.map(|entry| entry.grants.clone()),
            executable: bindings.is_some_and(|entry| entry.executable),
            task: None,
            motion: None,
            changes: None,
            failure: None,
        }
    }

    /**
     * Yield a single task for ordered execution. A deferred handler cannot
     * stage motion, modal changes or writes during preparation.
     */
    pub fn defer(&mut self, task: impl ExecutableInstruction) -> Result<(), InstructionError> {
        if !self.executable || self.task.is_some() {
            return Err(self.reject("runtime.invalid_defer", "expected one executable task"));
        }
        self.task = Some(Executable::new(task));
        Ok(())
    }

    /**
     * Remember the first violation even when an extension ignores the result.
     */
    fn reject(&mut self, code: &'static str, error: impl std::fmt::Display) -> InstructionError {
        let error = InstructionError::new(code, error.to_string());
        self.failure.get_or_insert(error).clone()
    }

    /**
     * Preserve the state failure category for program diagnostics.
     */
    fn state_error(&mut self, error: Error) -> InstructionError {
        let code = match error {
            Error::AccessDenied(_) => "state.access_denied",
            Error::UninitializedValue(_) => "state.uninitialized",
            Error::TypeMismatch(_) => "state.type_mismatch",
            Error::InvalidValue(_) => "state.invalid_value",
            Error::DuplicatePath(_) => "state.duplicate_write",
            Error::InvalidPath(_) => "state.invalid_path",
            _ => "state.failed",
        };
        self.reject(code, error)
    }

    /**
     * Read a declared typed dependency from this handler's linked grants.
     */
    pub fn read<T: Clone + 'static>(&mut self, path: &str) -> Result<T, InstructionError> {
        if self.executable
            && self.bindings.as_ref().is_some_and(|bindings| {
                bindings.lifetimes().any(|(name, lifetime)| {
                    name == path
                        && matches!(
                            lifetime,
                            StateLifetime::Runtime | StateLifetime::ProcessInput
                        )
                })
            })
        {
            return Err(self.reject("runtime.dynamic_read", "dynamic reads require execution"));
        }
        self.bindings
            .as_ref()
            .ok_or_else(|| Error::AccessDenied(path.into()))
            .and_then(|b| b.read::<T>(path)?.read())
            .map_err(|e| self.state_error(e))
    }

    /**
     * Stage one replacement. Duplicate paths and failed validations abort the draft.
     */
    pub fn write<T: Serialize + Send + Sync + 'static>(
        &mut self,
        path: &str,
        value: T,
    ) -> Result<(), InstructionError> {
        if self.executable {
            return Err(self.reject("runtime.deferred_write", "write during execution only"));
        }
        let result = (|| {
            let bindings = self
                .bindings
                .as_ref()
                .ok_or_else(|| Error::AccessDenied(path.into()))?;
            let writer = bindings.write::<T>(path)?;
            self.changes
                .get_or_insert_with(|| bindings.transaction())
                .set(&writer, value)
        })();
        result.map_err(|e| self.state_error(e))
    }
}

impl MotionContext for InstructionContext {
    /** Borrow the programmed endpoint in this draft. */
    fn programmed_position(&self) -> &Position {
        &self.modal.position
    }
    /** Read this draft's distance mode. */
    fn distance_mode(&self) -> DistanceMode {
        self.modal.mode
    }
    /** Stage a modal interpretation change. */
    fn set_distance_mode(&mut self, mode: DistanceMode) {
        if self.executable {
            self.reject("runtime.deferred_modal", "cannot change distance mode");
            return;
        }
        self.modal.mode = mode;
    }
    /** Interpret conventional feed in millimeters per minute. */
    fn feed_unit(&self) -> FeedUnit {
        FeedUnit::MillimetersPerMinute
    }
    /** Read the programmed feed. */
    fn feed_rate(&self) -> Option<FeedRate> {
        self.modal.feed
    }
    /** Stage the feed for subsequent blocks. */
    fn set_feed_rate(&mut self, feed: Option<FeedRate>) {
        if self.executable {
            self.reject("runtime.deferred_modal", "cannot change feed");
            return;
        }
        self.modal.feed = feed;
    }
    /** Stage one connected movement for admission to the streaming planner. */
    fn submit_linear(
        &mut self,
        target: Position,
        feed: FeedRate,
    ) -> Result<(), MotionContextError> {
        let result = if self.executable || self.motion.is_some() || self.bindings.is_none() {
            Err("linear submission unavailable".to_string())
        } else {
            LinearPath::new(self.modal.position.clone(), target.clone()).map_err(|e| e.to_string())
        };
        let path = result.map_err(|message| {
            self.reject("boundless.gcode.linear_motion_failed", &message);
            MotionContextError::Custom(message)
        })?;
        self.motion = Some(MotionBlock::new(path, feed));
        self.modal.position = target;
        Ok(())
    }
    /** The streaming linear planner has no dwell admission path. */
    fn submit_dwell(&mut self, _: std::time::Duration) -> Result<(), MotionContextError> {
        let message = "dwell is unavailable in the streaming planner";
        self.reject("boundless.gcode.dwell_failed", message);
        Err(MotionContextError::Custom(message.into()))
    }
}

/// Private VM host with one outstanding admission at most.
pub(crate) struct Context {
    program: Arc<Program>,
    pub modal: Modal,
    pub deferred: Option<(Executable, Bindings, SourceSpan)>,
    pending: Option<(InstructionContext, SourceSpan)>,
    pub failure: Option<Diagnostic>,
}

impl Context {
    /** Create fresh modal state, including explicit initial dialect selections. */
    pub fn new(program: Arc<Program>, position: Position) -> Result<Self, RuntimeError> {
        let mut initial = InstructionContext::draft(
            &Modal {
                position,
                mode: DistanceMode::Absolute,
                feed: None,
            },
            None,
        );
        for handler in program.environment.dialect.initial_instructions() {
            handler.initialize(&mut initial);
        }
        if let Some(error) = initial.failure {
            return Err(Diagnostic::configuration(error.code()).into());
        }
        Ok(Self::resume(program, initial.modal))
    }

    /** Bind fresh invocation indices while retaining committed modal fields. */
    pub fn resume(program: Arc<Program>, modal: Modal) -> Self {
        Self {
            program,
            modal,
            pending: None,
            deferred: None,
            failure: None,
        }
    }

    /** Publish the state batch before the infallible modal replacement. */
    fn commit(&mut self, draft: InstructionContext, span: SourceSpan) -> Result<(), Diagnostic> {
        if let Some(tx) = draft.changes {
            tx.commit().map_err(|error| {
                Diagnostic::at(
                    match error {
                        Error::InvalidWritePhase(_) => "state.invalid_write_phase",
                        _ => "state.commit_failed",
                    },
                    span,
                )
            })?;
        }
        self.modal = draft.modal;
        Ok(())
    }

    /**
     * Retire a full handoff only after planner admission. If final commit
     * fails, the caller discards the private planner before servicing it.
     */
    pub fn admit(
        &mut self,
        accept: impl FnOnce(MotionBlock) -> Result<(), RuntimeError>,
    ) -> Result<(), RuntimeError> {
        if let Some((mut draft, span)) = self.pending.take() {
            accept(draft.motion.take().expect("pending motion"))?;
            self.commit(draft, span)?;
        }
        Ok(())
    }
}

/**
 * Test the handoff before executing any extension. A retry therefore sees
 * exactly the state produced by the preceding accepted instruction.
 */
pub(crate) fn dispatch(
    context: &mut Context,
    arguments: &[Value],
    _: &mut [Option<Value>],
) -> HostOutcome {
    if context.pending.is_some() || context.deferred.is_some() {
        return HostOutcome::WouldBlock;
    }
    let program = Arc::clone(&context.program);
    let invocation = match arguments {
        [Value::Integer(index)] => usize::try_from(*index)
            .ok()
            .and_then(|i| program.compiled.invocations().get(i)),
        _ => None,
    };
    let Some(invocation) = invocation else {
        context.failure = Some(Diagnostic::configuration("runtime.invalid_invocation"));
        return HostOutcome::Failed(HostError::new(1));
    };
    let env = &program.environment;
    let selector = invocation.instruction.selector();
    let (Some(handler), Some(bindings)) = (
        env.dialect.instruction(selector),
        env.bindings.get(selector),
    ) else {
        context.failure = Some(Diagnostic::at("runtime.missing_handler", invocation.span));
        return HostOutcome::Failed(HostError::new(1));
    };
    let mut draft = InstructionContext::draft(&context.modal, Some(bindings));
    let result = handler.execute(invocation.instruction.arguments(), &mut draft);
    if let Some(error) = result.err().or(draft.failure.take()) {
        context.failure = Some(Diagnostic::at(error.code(), invocation.span));
        return HostOutcome::Failed(HostError::new(1));
    }
    if bindings.executable != draft.task.is_some() {
        context.failure = Some(Diagnostic::at("runtime.invalid_defer", invocation.span));
        return HostOutcome::Failed(HostError::new(1));
    }
    if let Some(task) = draft.task {
        context.deferred = Some((task, bindings.grants.clone(), invocation.span));
    } else if draft.motion.is_some() {
        context.pending = Some((draft, invocation.span));
    } else if let Err(error) = context.commit(draft, invocation.span) {
        context.failure = Some(error);
        return HostOutcome::Failed(HostError::new(1));
    }
    HostOutcome::Completed
}
