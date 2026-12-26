//! One blocking planner, two bounded ownership transfers and explicit EOF.
use super::*;
use crate::{
    producer::{Stream, planning_limits},
    ramp::{Ramp, ramp_width},
};
use boundless_runtime::{PlanningSession, RuntimeError};
use boundless_sdk::OperationStream;
use crossbeam_channel::{Receiver, SendTimeoutError, Sender, bounded};
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};
use std::thread;

pub(super) enum Message {
    Ready(Box<Entry>),
    End,
    Fault(&'static str),
}

pub(super) struct Pipeline {
    pub ready: Receiver<Message>,
    retired: Option<Sender<Box<Entry>>>,
    cancelled: Arc<AtomicBool>,
    planner: Option<thread::JoinHandle<()>>,
}

struct Producer {
    ready: Sender<Message>,
    retired: Receiver<Box<Entry>>,
    cancelled: Arc<AtomicBool>,
    axes: Vec<Axis>,
    limits: Limits,
    runtime: Option<Arc<Runtime>>,
    compatible: Box<dyn FnMut(AxisOwnership) -> bool + Send>,
}

impl Pipeline {
    /** Launch once. The caller waits only for first admission before startup. */
    pub fn spawn(
        operations: OperationStream,
        compatible: Box<dyn FnMut(AxisOwnership) -> bool + Send>,
        axes: &[Axis],
        limits: Limits,
        reference: Sample,
        runtime: Option<Arc<Runtime>>,
        capacity: usize,
    ) -> Result<Self, Error> {
        let (send, ready) = bounded(capacity);
        let (retired, reclaim) = bounded(capacity + 2);
        let cancelled = Arc::new(AtomicBool::new(false));
        let mut producer = Producer {
            ready: send,
            retired: reclaim,
            cancelled: cancelled.clone(),
            axes: axes.to_vec(),
            limits,
            runtime,
            compatible,
        };
        let planner = thread::Builder::new()
            .name("mixed-planner".into())
            .spawn(move || {
                let result = producer.produce(operations, reference);
                producer.send(
                    &producer.ready,
                    match result {
                        Ok(()) => Message::End,
                        Err(code) => Message::Fault(code),
                    },
                );
                // Stay available to retire the final entries after EOF.
                while producer.retired.recv().is_ok() {}
            })
            .map_err(|_| Error::Unavailable)?;
        Ok(Self {
            ready,
            retired: Some(retired),
            cancelled,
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
        self.cancelled.store(true, Ordering::Release);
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
        !self.cancelled.load(Ordering::Acquire)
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
        let count = self.axes.len();
        let size = operations.traversal_capacity();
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
            let origin = reference.command;
            if let MotionOperation::Planned(first) = op {
                let runtime = self.runtime.as_deref().ok_or("MISSING_DIALECT")?;
                let ownership = AxisOwnership::all(count).map_err(|_| "AXIS_COUNT")?;
                if !(self.compatible)(ownership) {
                    return Err("AXIS_OWNERSHIP");
                }
                let width = ramp_width(self.limits).map_err(|_| "RAMP_LIMIT")?;
                let (points, receiver) = bounded(2 * width + 256);
                let (done, terminal) = bounded(1);
                let stream = Stream {
                    ownership,
                    points: receiver,
                    terminal,
                    ramp: Ramp::new(width),
                };
                let source = Source::Planned(Box::new((
                    super::super::path_clock::Clock::new(ownership),
                    Some(stream),
                )));
                let mut pending = Some(Box::new(Entry {
                    origin,
                    source,
                    index,
                }));
                let initial: Vec<_> = origin[..count].iter().map(|s| s.position).collect();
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
                let result = session
                    .run(
                        runtime,
                        chunks,
                        &initial,
                        planning_limits(self.limits),
                        || self.running(),
                        |positions| {
                            let mut point = [0.; MAX_AXES];
                            point[..count].copy_from_slice(positions);
                            if !self.send(&points, point) {
                                return false;
                            }
                            if let Some(entry) = pending.take()
                                && !self.send(&self.ready, Message::Ready(entry))
                            {
                                return false;
                            }
                            for (axis, &position) in positions.iter().enumerate() {
                                reference.command[axis].position = position;
                                reference.feedback[axis].position = position;
                                reference.feedback[axis].velocity = 0.;
                            }
                            true
                        },
                    )
                    .map_err(|err| match err {
                        RuntimeError::Diagnostic(d) => d.code,
                        _ => "RUNTIME_FAULT",
                    });
                let _ = done.try_send(result);
                result?;
                if pending.is_some() {
                    return Err("EMPTY_PLANNED_RUN");
                }
            } else {
                if matches!(&op,MotionOperation::Traversal{sequence,..} if sequence.items.len()>size)
                {
                    return Err("TRAVERSAL_CAPACITY");
                }
                let source = Source::bind(op, &self.axes, self.limits, &mut reference)
                    .map_err(|_| "INVALID_OPERATION")?;
                let slots = source.axis_ownership(count).map_err(|_| "AXIS_COUNT")?;
                if !(self.compatible)(slots) {
                    return Err("AXIS_OWNERSHIP");
                }
                if !self.send(
                    &self.ready,
                    Message::Ready(Box::new(Entry {
                        origin,
                        source,
                        index,
                    })),
                ) {
                    break;
                }
            }
        }
        if consumed != total {
            return Err("OPERATION_COUNT");
        }
        Ok(())
    }
}
