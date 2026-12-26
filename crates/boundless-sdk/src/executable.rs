//! Single-use asynchronous instructions. The off-worker executor polls waits
//! on logical ticks and process notifications and owns cancellation, timeout and fault handling.

use crate::MotionOperation;
use crate::state::{AuthorizedTransaction, Bindings, StateLifetime};
use serde::Serialize;
use std::future::{Future, poll_fn};
use std::pin::Pin;
use std::sync::Arc;
use std::task::Poll;
use std::time::Duration;

/// Permission to prepare subsequent operations while preserving execution order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PlanningPolicy {
    /// Resume planning after successful completion.
    #[default]
    Barrier,
    /// Permit lookahead while restricting effects to runtime state.
    Continue,
}

/// Cooperative status of this instruction instance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InstructionLifecycle {
    Active,
    Paused,
    Cancelled,
}

/// An instruction fault suitable for propagation across the host boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct ExecutionError(pub &'static str);

type ExecutionFuture =
    Pin<Box<dyn Future<Output = Result<InstructionCompletion, ExecutionError>> + Send>>;

/// A single invocation. The host enforces timeout in active time.
pub trait ExecutableInstruction: Send + 'static {
    /**
     * Choose explicitly whether preparation may cross this instruction.
     */
    fn planning(&self) -> PlanningPolicy {
        PlanningPolicy::Barrier
    }

    /**
     * Limit active execution time, allowing indefinite waits by default.
     */
    fn timeout(&self) -> Option<Duration> {
        None
    }

    /**
     * Return the token produced by the supplied context on success.
     */
    fn execute(
        self,
        ctx: ExecutionContext,
    ) -> impl Future<Output = Result<InstructionCompletion, ExecutionError>> + Send + 'static;
}

/// Type-erased instruction with planning and timeout captured once at admission.
pub struct Executable {
    policy: PlanningPolicy,
    timeout: Option<Duration>,
    run: Box<dyn FnOnce(ExecutionContext) -> ExecutionFuture + Send>,
}

impl Executable {
    /**
     * Capture one instruction for deferred execution.
     */
    pub fn new(instruction: impl ExecutableInstruction) -> Self {
        Self {
            policy: instruction.planning(),
            timeout: instruction.timeout(),
            run: Box::new(move |ctx| Box::pin(instruction.execute(ctx))),
        }
    }

    /**
     * Return the admitted planning contract.
     */
    pub fn planning(&self) -> PlanningPolicy {
        self.policy
    }

    /**
     * Return the optional active-time budget.
     */
    pub fn timeout(&self) -> Option<Duration> {
        self.timeout
    }

    /**
     * Start the instruction under its admitted policy.
     */
    pub fn execute(self, ctx: ExecutionContext) -> ExecutionFuture {
        if self.policy != ctx.policy {
            return Box::pin(async { Err(ExecutionError("planning policy mismatch")) });
        }
        (self.run)(ctx)
    }
}

/// Trusted services scoped to a single execution. Cancellation must be permanent.
/// The host serializes lifecycle transitions with effect publication.
pub trait ExecutionHost: Send + Sync {
    /**
     * Inspect the current lifecycle without advancing execution.
     */
    fn lifecycle(&self) -> InstructionLifecycle;
    /** A permanent host revocation flag, checked under the publication lock. */
    fn cancellation(&self) -> Option<&std::sync::atomic::AtomicBool> {
        None
    }
    /**
     * Return elapsed logical time excluding pauses.
     */
    fn active_time(&self) -> Duration;
    /**
     * Reject stale, missing or invalid mapped samples.
     */
    fn check_input(&self, path: &str) -> Result<(), ExecutionError>;
    /**
     * Confirm successful HAL exchange of the specified publication.
     */
    fn transmitted(&self, path: &str, version: u64) -> Result<bool, ExecutionError>;
    /**
     * Submit and await settlement through the existing motion executor.
     */
    fn motion(
        &self,
        operation: MotionOperation,
    ) -> Pin<Box<dyn Future<Output = Result<(), ExecutionError>> + Send + '_>>;
}

/// A private allocation distinguishes instances even when they share a host.
struct Instance {
    host: Arc<dyn ExecutionHost>,
}

/// Terminal evidence, consumed by the executor.
pub struct InstructionCompletion(Arc<Instance>);

/// Retained by the executor until the instruction returns.
pub struct CompletionKey(Arc<Instance>);

impl CompletionKey {
    /**
     * Consume both halves once. Retain the token across a pause racing
     * the final poll and recheck cancellation after each host notification.
     */
    pub fn accept(
        self,
        completion: InstructionCompletion,
        mut wait: impl FnMut() -> bool,
    ) -> Result<(), ExecutionError> {
        if !Arc::ptr_eq(&self.0, &completion.0) {
            return Err(ExecutionError("INVALID_COMPLETION"));
        }
        loop {
            match self.0.host.lifecycle() {
                InstructionLifecycle::Active => return Ok(()),
                InstructionLifecycle::Paused if wait() => continue,
                _ => return Err(ExecutionError("INSTRUCTION_CANCELLED")),
            }
        }
    }
}

/// Restricted dependencies and effects for one instruction.
pub struct ExecutionContext {
    bindings: Bindings,
    policy: PlanningPolicy,
    instance: Arc<Instance>,
}

impl ExecutionContext {
    /**
     * Split instruction capabilities from the executor's acknowledgement key.
     */
    pub fn new(
        bindings: Bindings,
        policy: PlanningPolicy,
        host: Arc<dyn ExecutionHost>,
    ) -> (Self, CompletionKey) {
        let instance = Arc::new(Instance { host });
        let key = CompletionKey(instance.clone());
        (
            Self {
                bindings,
                policy,
                instance,
            },
            key,
        )
    }

    /**
     * Observe pause and cancellation directly.
     */
    pub fn lifecycle(&self) -> InstructionLifecycle {
        self.instance.host.lifecycle()
    }

    /**
     * An admitted poll can finish synchronous reads or stage values during
     * a concurrent pause. Publication and acknowledgement wait for resume.
     */
    fn check_live(&self) -> Result<(), ExecutionError> {
        match self.lifecycle() {
            InstructionLifecycle::Active | InstructionLifecycle::Paused => Ok(()),
            InstructionLifecycle::Cancelled => Err(ExecutionError("instruction cancelled")),
        }
    }

    /**
     * Suspend until a host tick satisfies the condition or revokes the instance.
     */
    async fn until(
        &self,
        mut condition: impl FnMut() -> Result<bool, ExecutionError>,
    ) -> Result<(), ExecutionError> {
        poll_fn(|_| match self.lifecycle() {
            InstructionLifecycle::Paused => Poll::Pending,
            InstructionLifecycle::Cancelled => {
                Poll::Ready(Err(ExecutionError("instruction cancelled")))
            }
            InstructionLifecycle::Active => match condition() {
                Ok(false) => Poll::Pending,
                result => Poll::Ready(result.map(|_| ())),
            },
        })
        .await
    }

    /**
     * Read a declared dependency and validate process input freshness.
     */
    pub fn read<T: Clone + 'static>(&self, path: &str) -> Result<T, ExecutionError> {
        self.check_live()?;
        let reader = self
            .bindings
            .read::<T>(path)
            .map_err(|_| ExecutionError("state read denied or type mismatch"))?;
        if self.lifetime(path)? == StateLifetime::ProcessInput {
            self.instance.host.check_input(path)?;
        }
        reader
            .read()
            .map_err(|_| ExecutionError("state unavailable or stale"))
    }

    /**
     * Resolve immutable registration metadata independently of path spelling.
     */
    fn lifetime(&self, path: &str) -> Result<StateLifetime, ExecutionError> {
        self.bindings
            .lifetimes()
            .find(|(name, _)| *name == path)
            .map(|(_, lifetime)| lifetime)
            .ok_or(ExecutionError("undeclared state dependency"))
    }

    /**
     * Publish one value to the registry in one generation. Mapped outputs
     * reserve the next available exchange. A busy output rejects the entire
     * transaction without changing state.
     */
    pub async fn write<T: Serialize + Send + Sync + 'static>(
        &self,
        path: &str,
        value: T,
    ) -> Result<(), ExecutionError> {
        self.transaction(|tx| tx.set(path, value)).await
    }

    /**
     * Commit once, then wait for this generation's successful HAL exchange.
     * Physical feedback requires a separate input read.
     */
    pub async fn write_transmitted<T: Serialize + Send + Sync + 'static>(
        &self,
        path: &str,
        value: T,
    ) -> Result<(), ExecutionError> {
        let version = self.publish(|tx| tx.set(path, value)).await?;
        self.until(|| self.instance.host.transmitted(path, version))
            .await
    }

    /**
     * Stage and atomically publish a batch. A failed stage poisons the batch.
     */
    pub async fn transaction(
        &self,
        stage: impl FnOnce(&mut InstructionTransaction<'_>) -> Result<(), ExecutionError>,
    ) -> Result<(), ExecutionError> {
        self.publish(stage).await.map(|_| ())
    }

    /**
     * Keep the raw transaction private and recheck cancellation before publication.
     */
    async fn publish(
        &self,
        stage: impl FnOnce(&mut InstructionTransaction<'_>) -> Result<(), ExecutionError>,
    ) -> Result<u64, ExecutionError> {
        self.until(|| Ok(true)).await?;
        let mut batch = InstructionTransaction {
            context: self,
            pending: Some(self.bindings.transaction()),
        };
        stage(&mut batch)?;
        self.until(|| Ok(true)).await?;
        batch
            .pending
            .ok_or(ExecutionError("transaction aborted"))?
            .commit_unless_cancelled(self.instance.host.cancellation())
            .map_err(|error| match error {
                boundless_state::Error::OutputBusy => ExecutionError("process output busy"),
                boundless_state::Error::OutputClosed => ExecutionError("process output closed"),
                _ => ExecutionError("state commit rejected"),
            })
    }

    /**
     * Evaluate the predicate on the latest authorized sample at each active
     * poll. An already matching value suffices. This is not an edge wait.
     * Missing, stale or invalid mapped feedback fails the read.
     */
    pub async fn wait_until<T: Clone + 'static>(
        &self,
        path: &str,
        mut predicate: impl FnMut(T) -> bool,
    ) -> Result<(), ExecutionError> {
        self.until(|| self.read(path).map(&mut predicate)).await
    }

    /**
     * Wait for elapsed active time, excluding pauses.
     */
    pub async fn sleep(&self, duration: Duration) -> Result<(), ExecutionError> {
        self.until(|| Ok(true)).await?;
        let start = self.instance.host.active_time();
        self.until(|| Ok(self.instance.host.active_time().saturating_sub(start) >= duration))
            .await
    }

    /**
     * Await authorized movement before proceeding.
     */
    pub async fn motion(&self, operation: MotionOperation) -> Result<(), ExecutionError> {
        if self.policy == PlanningPolicy::Continue {
            return Err(ExecutionError("Continue forbids motion"));
        }
        self.until(|| Ok(true)).await?;
        let mut motion = self.instance.host.motion(operation);
        poll_fn(|cx| match self.lifecycle() {
            InstructionLifecycle::Paused => Poll::Pending,
            InstructionLifecycle::Cancelled => {
                Poll::Ready(Err(ExecutionError("instruction cancelled")))
            }
            InstructionLifecycle::Active => motion.as_mut().poll(cx),
        })
        .await
    }

    /**
     * Consume all context capabilities to issue a unique terminal token.
     */
    pub fn complete(self) -> Result<InstructionCompletion, ExecutionError> {
        self.check_live()?;
        Ok(InstructionCompletion(self.instance))
    }
}

/// Borrowed staging surface. Only the context can commit or obtain writers.
pub struct InstructionTransaction<'a> {
    context: &'a ExecutionContext,
    pending: Option<AuthorizedTransaction>,
}

impl InstructionTransaction<'_> {
    /**
     * Validate the lifetime and write grant before staging each value.
     */
    pub fn set<T: Serialize + Send + Sync + 'static>(
        &mut self,
        path: &str,
        value: T,
    ) -> Result<(), ExecutionError> {
        let mut pending = self
            .pending
            .take()
            .ok_or(ExecutionError("transaction aborted"))?;
        self.context.check_live()?;
        match self.context.lifetime(path)? {
            StateLifetime::Runtime => {}
            StateLifetime::ProcessInput => {
                return Err(ExecutionError("process inputs are host-owned"));
            }
            _ if self.context.policy == PlanningPolicy::Continue => {
                return Err(ExecutionError("Continue requires runtime state"));
            }
            _ => {}
        }
        let writer = self
            .context
            .bindings
            .write(path)
            .map_err(|_| ExecutionError("state write denied or type mismatch"))?;
        pending
            .set(&writer, value)
            .map_err(|_| ExecutionError("invalid state update"))?;
        self.pending = Some(pending);
        Ok(())
    }
}
