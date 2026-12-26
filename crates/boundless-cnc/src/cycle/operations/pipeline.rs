//! One blocking planner, two bounded ownership transfers and explicit EOF.
use super::*;
use crate::{
    producer::{Stream, planning_limits},
    ramp::{Ramp, ramp_width},
};
use boundless_runtime::OrderedEvent;
use boundless_runtime::{PlanningSession, RuntimeError};
use boundless_sdk::OperationStream;
use crossbeam_channel::{Receiver, SendTimeoutError, Sender, bounded};
use instruction::{Control, Job, Request};
use std::sync::{Arc, atomic::Ordering};
use std::thread;

pub(super) enum Message {
    Ready(Box<Entry>),
    End,
    Fault(&'static str),
}

pub(super) struct Pipeline {
    pub ready: Receiver<Message>,
    retired: Option<Sender<Box<Entry>>>,
    pub control: Arc<Control>,
    planner: Option<thread::JoinHandle<()>>,
}

struct Producer {
    ready: Sender<Message>,
    retired: Receiver<Box<Entry>>,
    control: Arc<Control>,
    process: Option<(boundless_state::Registry, Arc<crate::process::Publisher>)>,
    jobs: Option<Sender<Job>>,
    size: usize,
    axes: Vec<Axis>,
    limits: Limits,
    runtime: Option<Arc<Runtime>>,
    compatible: Box<dyn FnMut(AxisOwnership) -> bool + Send>,
}

impl Pipeline {
    /** Launch once. The caller waits only for first admission before startup. */
    #[allow(clippy::too_many_arguments)]
    pub fn spawn(
        operations: OperationStream,
        compatible: Box<dyn FnMut(AxisOwnership) -> bool + Send>,
        axes: &[Axis],
        limits: Limits,
        reference: Sample,
        runtime: Option<Arc<Runtime>>,
        capacity: usize,
        process: Option<(boundless_state::Registry, Arc<crate::process::Publisher>)>,
    ) -> Result<Self, Error> {
        let (send, ready) = bounded(capacity);
        let (retired, reclaim) = bounded(capacity + 2);
        let control = Control::new();
        if let Some((_, publisher)) = &process {
            let _ = publisher.wake.set(control.wake.clone());
        }
        let mut producer = Producer {
            ready: send,
            retired: reclaim,
            control: control.clone(),
            process,
            jobs: None,
            size: operations.traversal_capacity(),
            axes: axes.to_vec(),
            limits,
            runtime,
            compatible,
        };
        let planner = thread::Builder::new()
            .name("mixed-planner".into())
            .spawn(move || {
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    producer.produce(operations, reference)
                }))
                .unwrap_or(Err("PREPARATION_PANIC"));
                producer.send(
                    &producer.ready,
                    match result {
                        Ok(()) => Message::End,
                        Err(code) => Message::Fault(code),
                    },
                );
                drop(producer.jobs.take());
                // Stay available to retire the final entries after EOF.
                while producer.retired.recv().is_ok() {}
            })
            .map_err(|_| Error::Unavailable)?;
        Ok(Self {
            ready,
            retired: Some(retired),
            control,
            planner: Some(planner),
        })
    }

    /** Return ownership without waiting. The sender lives until teardown. */
    pub fn retire(
        &self,
        entry: Box<Entry>,
    ) -> Result<(), crossbeam_channel::TrySendError<Box<Entry>>> {
        self.retired.as_ref().unwrap().try_send(entry)
    }

    /** Stop future preparation without interrupting the clock's braking reserve. */
    pub fn cancel(&self) {
        self.control.cancel();
    }
}

impl Drop for Pipeline {
    /** Only at teardown, after the last cyclic evaluation. */
    fn drop(&mut self) {
        self.cancel();
        drop(self.retired.take());
        if let Some(thread) = self.planner.take() {
            let _ = thread.join();
        }
    }
}

impl Producer {
    /** Observe cancellation even while the consumer is paused or shutting down. */
    fn running(&self) -> bool {
        !self.control.cancelled.load(Ordering::Acquire)
    }

    /** Retain the exact unsent value on saturation, reclaiming completed entries. */
    fn send<T>(&self, channel: &Sender<T>, mut value: T) -> bool {
        while self.running() {
            while self.retired.try_recv().is_ok() {}
            match channel.send_timeout(value, Duration::from_millis(2)) {
                Ok(()) => return true,
                Err(SendTimeoutError::Timeout(item)) => value = item,
                Err(SendTimeoutError::Disconnected(_)) => break,
            }
        }
        false
    }

    /** Track the programmed reference privately. Only the worker tests settlement. */
    fn produce(
        &mut self,
        operations: OperationStream,
        mut reference: Sample,
    ) -> Result<(), &'static str> {
        let total = operations.len();
        let mut consumed = 0;
        let mut operations = operations.enumerate().peekable();
        let mut session = PlanningSession::new();
        while self.running() {
            let Some((index, op)) = operations.next() else {
                break;
            };
            if index >= total {
                return Err("OPERATION_COUNT");
            }
            consumed = index + 1;
            if let MotionOperation::Planned(first) = op {
                let chunks = std::iter::once(first).chain(std::iter::from_fn(|| {
                    let (i, MotionOperation::Planned(text)) = operations.next_if(|(i, op)| {
                        *i < total && matches!(op, MotionOperation::Planned(_))
                    })?
                    else {
                        unreachable!()
                    };
                    consumed = i + 1;
                    Some(text)
                }));
                self.planned(index, &mut reference, &mut session, chunks, false)?;
            } else {
                self.bind(index, &mut reference, op)?;
            }
        }
        if consumed != total {
            return Err("OPERATION_COUNT");
        }
        Ok(())
    }

    /** Admit the exact source once. Backpressure never discards an entry. */
    fn enqueue(&self, index: usize, origin: [Setpoint; MAX_AXES], source: Source) -> Outcome {
        self.send(
            &self.ready,
            Message::Ready(Box::new(Entry {
                origin,
                source,
                index,
            })),
        )
        .then_some(())
        .ok_or("CANCELLED")
    }

    fn bind(&mut self, index: usize, reference: &mut Sample, op: MotionOperation) -> Outcome {
        if matches!(&op,MotionOperation::Traversal{sequence,..} if sequence.items.len()>self.size) {
            return Err("TRAVERSAL_CAPACITY");
        }
        let origin = reference.command;
        let source = Source::bind(op, &self.axes, self.limits, reference)
            .map_err(|_| "INVALID_OPERATION")?;
        let slots = source
            .axis_ownership(self.axes.len())
            .map_err(|_| "AXIS_COUNT")?;
        if !(self.compatible)(slots) {
            return Err("AXIS_OWNERSHIP");
        }
        self.enqueue(index, origin, source)
    }

    /** Every instruction closes the current clock. A later point lazily opens another. */
    fn planned(
        &mut self,
        index: usize,
        reference: &mut Sample,
        session: &mut PlanningSession,
        chunks: impl Iterator<Item = String>,
        nested: bool,
    ) -> Outcome {
        let runtime = self.runtime.clone().ok_or("MISSING_DIALECT")?;
        let count = self.axes.len();
        let ownership = AxisOwnership::all(count).map_err(|_| "AXIS_COUNT")?;
        if !(self.compatible)(ownership) {
            return Err("AXIS_OWNERSHIP");
        }
        let width = ramp_width(self.limits).map_err(|_| "RAMP_LIMIT")?;
        let initial: Vec<_> = reference.command[..count]
            .iter()
            .map(|s| s.position)
            .collect();
        let control = self.control.clone();
        let mut span: Option<(Sender<[f64; MAX_AXES]>, Sender<Outcome>)> = None;
        let mut admitted = false;
        let result = session
            .run_ordered(
                &runtime,
                chunks,
                &initial,
                planning_limits(self.limits),
                || !control.cancelled.load(Ordering::Acquire),
                |event| {
                    match event {
                        OrderedEvent::Point(positions) => {
                            let mut point = [0.; MAX_AXES];
                            point[..count].copy_from_slice(positions);
                            if let Some((points, _)) = &span {
                                if !self.send(points, point) {
                                    return Err("CANCELLED");
                                }
                            } else {
                                let (points, receiver) = bounded(2 * width + 256);
                                let (done, terminal) = bounded(1);
                                let stream = Stream {
                                    ownership,
                                    points: receiver,
                                    terminal,
                                    ramp: Ramp::new(width),
                                };
                                points.try_send(point).map_err(|_| "SAMPLE_QUEUE")?;
                                let source = Source::Planned(Box::new((
                                    super::super::path_clock::Clock::new(ownership),
                                    Some(stream),
                                )));
                                self.enqueue(index, reference.command, source)?;
                                span = Some((points, done));
                            }
                            for (axis, &position) in positions.iter().enumerate() {
                                reference.command[axis].position = position;
                                reference.feedback[axis].position = position;
                                reference.feedback[axis].velocity = 0.;
                            }
                        }
                        OrderedEvent::Instruction {
                            task,
                            bindings,
                            position,
                            session,
                        } => {
                            if nested {
                                return Err("NESTED_INSTRUCTION");
                            }
                            if let Some((_, done)) = span.take() {
                                let _ = done.try_send(Ok(()));
                            }
                            let process = match &self.process {
                                Some((registry, process)) if bindings.belongs_to(registry) => {
                                    Some(process.clone())
                                }
                                Some(_) => return Err("PROCESS_REGISTRY_MISMATCH"),
                                None => None,
                            };
                            let (job, fence, requests) =
                                Job::new(control.clone(), task, bindings, process);
                            if self.jobs.is_none() {
                                let (send, recv) = bounded(self.ready.capacity().unwrap() + 1);
                                thread::Builder::new()
                                    .name("instruction-executor".into())
                                    .spawn(move || Job::serve(recv))
                                    .map_err(|_| "EXECUTOR_UNAVAILABLE")?;
                                self.jobs = Some(send);
                            }
                            if !self.send(self.jobs.as_ref().unwrap(), job) {
                                return Err("EXECUTOR_LOST");
                            }
                            self.enqueue(
                                index,
                                reference.command,
                                Source::Instruction(fence.clone()),
                            )?;
                            if let Some(requests) = requests {
                                loop {
                                    if !self.running() {
                                        return Err("CANCELLED");
                                    }
                                    while self.retired.try_recv().is_ok() {}
                                    match requests.recv_timeout(Duration::from_millis(2)) {
                                        Ok(Request::Finished(result)) => {
                                            result?;
                                            break;
                                        }
                                        Ok(Request::Motion(op)) => {
                                            match *op {
                                                MotionOperation::Planned(chunk) => self.planned(
                                                    index,
                                                    reference,
                                                    session,
                                                    std::iter::once(chunk),
                                                    true,
                                                )?,
                                                other => self.bind(index, reference, other)?,
                                            }
                                            self.enqueue(
                                                index,
                                                reference.command,
                                                Source::Instruction(fence.clone()),
                                            )?;
                                        }
                                        Err(crossbeam_channel::RecvTimeoutError::Disconnected) => {
                                            return Err("EXECUTOR_LOST");
                                        }
                                        Err(_) => {}
                                    }
                                }
                                for (slot, setpoint) in position.iter_mut().zip(reference.command) {
                                    *slot = setpoint.position;
                                }
                            }
                        }
                    }
                    admitted = true;
                    Ok(())
                },
            )
            .map_err(|e| match e {
                RuntimeError::Diagnostic(d) => d.code,
                _ => "RUNTIME_FAULT",
            });
        if let Some((_, done)) = span {
            // Stop owns the braking reserve. Producer cancellation must never
            // turn an orderly stop into an asynchronous planner error.
            let _ = done.try_send(if self.running() { result } else { Ok(()) });
        }
        result?;
        if !admitted {
            return Err("EMPTY_PLANNED_RUN");
        }
        Ok(())
    }
}
type Outcome = Result<(), &'static str>;
