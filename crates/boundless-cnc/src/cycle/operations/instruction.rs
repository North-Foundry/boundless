//! A stationary execution fence. Only the off-cycle executor owns user futures.
use super::*;
use boundless_sdk::{executable::*, state::Bindings};
use crossbeam_channel::{Receiver, Sender, TryRecvError, bounded};
use std::{
    future::{Future, poll_fn},
    pin::Pin,
    sync::atomic::{AtomicBool, AtomicU64, Ordering::*},
    task::Poll,
};

type Outcome = Result<(), &'static str>;
pub(super) type Process = Option<Arc<crate::process::Publisher>>;

/// Shared logical clock. A capacity-one channel coalesces tick notifications.
pub(super) struct Control {
    pub cancelled: AtomicBool,
    pub executing: AtomicBool,
    pub paused: AtomicBool,
    pub elapsed: AtomicU64,
    pub deadline: AtomicU64,
    pub(super) wake: Sender<()>,
    ticks: Receiver<()>,
}
impl Control {
    pub fn new() -> Arc<Self> {
        let (wake, ticks) = bounded(1);
        Arc::new(Self {
            executing: false.into(),
            cancelled: false.into(),
            paused: false.into(),
            elapsed: 0.into(),
            deadline: u64::MAX.into(),
            wake,
            ticks,
        })
    }
    pub fn notify(&self) {
        let _ = self.wake.try_send(());
    }
    pub fn cancel(&self) {
        self.cancelled.store(true, Release);
        self.notify();
    }
    fn wait(&self) -> bool {
        !self.cancelled.load(Acquire) && self.ticks.recv().is_ok() && !self.cancelled.load(Acquire)
    }
}

/// A subsequent activation is proof the previous requested motion settled.
struct Host {
    control: Arc<Control>,
    generation: AtomicU64,
    revoked: AtomicBool,
    pending: AtomicBool,
    requests: Option<Sender<Request>>,
    signal: Sender<Signal>,
    process: Process,
}
pub(super) enum Request {
    Motion(Box<MotionOperation>),
    Finished(Outcome),
}
enum Signal {
    Child,
    Done(Outcome),
}

impl ExecutionHost for Host {
    fn cancellation(&self) -> Option<&AtomicBool> {
        Some(&self.control.cancelled)
    }

    fn lifecycle(&self) -> InstructionLifecycle {
        if self.revoked.load(Acquire) || self.control.cancelled.load(Acquire) {
            InstructionLifecycle::Cancelled
        } else if self.control.paused.load(Acquire) {
            InstructionLifecycle::Paused
        } else {
            InstructionLifecycle::Active
        }
    }
    fn active_time(&self) -> Duration {
        Duration::from_nanos(self.control.elapsed.load(Acquire))
    }
    fn check_input(&self, path: &str) -> Result<(), ExecutionError> {
        if let Some(process) = &self.process {
            process.check_input(path).map_err(ExecutionError)?;
        }
        Ok(())
    }
    fn transmitted(&self, path: &str, version: u64) -> Result<bool, ExecutionError> {
        self.process
            .as_ref()
            .ok_or(ExecutionError("NO_PROCESS_MAPPING"))?
            .transmitted(path, version)
            .map_err(ExecutionError)
    }
    fn motion(
        &self,
        operation: MotionOperation,
    ) -> Pin<Box<dyn Future<Output = Result<(), ExecutionError>> + Send + '_>> {
        Box::pin(async move {
            let requests = self
                .requests
                .as_ref()
                .ok_or(ExecutionError("MOTION_FORBIDDEN"))?;
            if self.pending.swap(true, AcqRel) {
                return Err(ExecutionError("MOTION_BUSY"));
            }
            let current = self.generation.load(Acquire);
            requests
                .try_send(Request::Motion(Box::new(operation)))
                .map_err(|_| ExecutionError("MOTION_REJECTED"))?;
            self.signal
                .try_send(Signal::Child)
                .map_err(|_| ExecutionError("INSTRUCTION_CANCELLED"))?;
            poll_fn(|_| {
                if self.generation.load(Acquire) != current {
                    self.pending.store(false, Release);
                    Poll::Ready(Ok(()))
                } else {
                    Poll::Pending
                }
            })
            .await
        })
    }
}

/// Each job is a distinct capability and owns exactly one completion route.
pub(super) struct Job {
    host: Arc<Host>,
    task: Executable,
    bindings: Bindings,
}
impl Job {
    pub fn new(
        control: Arc<Control>,
        task: Executable,
        bindings: Bindings,
        process: Process,
    ) -> (Self, Instruction, Option<Receiver<Request>>) {
        let (signal, events) = bounded(1);
        let (tx, rx) = bounded(1);
        let blocking = task.planning() == PlanningPolicy::Barrier;
        let host = Arc::new(Host {
            control,
            generation: 0.into(),
            revoked: false.into(),
            pending: false.into(),
            requests: blocking.then_some(tx),
            signal,
            process,
        });
        let fence = Instruction {
            host: host.clone(),
            events,
            state: Execution::Empty,
            fault: None,
            timeout: task.timeout(),
        };
        (
            Self {
                host,
                task,
                bindings,
            },
            fence,
            blocking.then_some(rx),
        )
    }

    /** One executor per mixed program, independent of both planner and actor. */
    pub fn serve(jobs: Receiver<Self>) {
        while let Ok(Self {
            host,
            task,
            bindings,
        }) = jobs.recv()
        {
            let control = &host.control;
            while host.generation.load(Acquire) == 0 {
                if !control.wait() {
                    return;
                }
            }
            if control.cancelled.load(Acquire) {
                return;
            }
            let mut result =
                boundless_runtime::execute_instruction(task, bindings, host.clone(), || {
                    control.wait()
                })
                .map_err(|e| e.0);
            host.revoked.store(true, Release);
            if host.pending.load(Acquire) && result.is_ok() {
                result = Err("UNAWAITED_MOTION");
            }
            if let Some(sender) = &host.requests {
                let _ = sender.send(Request::Finished(result));
            }
            let _ = host.signal.send(Signal::Done(result));
            if result.is_err() {
                return;
            }
        }
    }
}

#[derive(Clone)]
pub(super) struct Instruction {
    host: Arc<Host>,
    events: Receiver<Signal>,
    state: Execution,
    fault: Option<&'static str>,
    timeout: Option<Duration>,
}
impl Instruction {
    pub fn status(&self) -> (Execution, Option<&'static str>) {
        (self.state, self.fault)
    }
    pub fn apply(&mut self, action: Action<()>) {
        self.state = match action {
            Action::Start(()) => {
                if self.host.generation.load(Acquire) == 0 {
                    self.host.control.executing.store(true, Release);
                    self.host.control.elapsed.store(0, Release);
                    self.host.control.deadline.store(
                        self.timeout
                            .map_or(u64::MAX, |v| v.as_nanos().min(u64::MAX as u128) as u64),
                        Release,
                    );
                }
                self.host.generation.fetch_add(1, Release);
                self.host.control.notify();
                Execution::Running
            }
            Action::Stop => Execution::Stopped,
            Action::Pause => Execution::Paused,
            Action::Resume => Execution::Running,
        }
    }
    pub fn prepare(&mut self) {
        if self.state != Execution::Running {
            return;
        }
        match self.events.try_recv() {
            Ok(Signal::Child) => self.state = Execution::Completed,
            Ok(Signal::Done(Ok(()))) => {
                self.host.control.executing.store(false, Release);
                self.host.control.deadline.store(u64::MAX, Release);
                self.state = Execution::Completed;
            }
            Ok(Signal::Done(Err(code))) => {
                self.fault = Some(code);
                self.state = Execution::Faulted;
            }
            Err(TryRecvError::Empty) => self.host.control.notify(),
            Err(TryRecvError::Disconnected) => {
                self.fault = Some("INSTRUCTION_LOST");
                self.state = Execution::Faulted;
            }
        }
    }
}
