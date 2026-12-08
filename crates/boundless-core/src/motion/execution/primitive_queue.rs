use std::collections::VecDeque;

use crate::{ExecutionError, MotionPrimitive, PrimitiveId};

pub(super) struct QueuedPrimitive<'execution> {
    pub(super) identifier: PrimitiveId,
    pub(super) primitive: Box<dyn MotionPrimitive + 'execution>,
}

pub(super) struct PrimitiveQueue<'execution> {
    next_id: Option<u64>,
    pending: VecDeque<QueuedPrimitive<'execution>>,
}

impl<'execution> PrimitiveQueue<'execution> {
    /**
     * Start a queue with deterministic, zero-based identifiers.
     */
    pub(super) fn new() -> Self {
        Self {
            next_id: Some(0),
            pending: VecDeque::new(),
        }
    }

    /**
     * Enqueue a primitive, preserving previously assigned identities across clears.
     */
    pub(super) fn push(
        &mut self,
        primitive: Box<dyn MotionPrimitive + 'execution>,
    ) -> Result<PrimitiveId, ExecutionError> {
        let value = self
            .next_id
            .ok_or(ExecutionError::PrimitiveIdentifiersExhausted)?;
        let identifier = PrimitiveId::new(value);
        self.next_id = value.checked_add(1);
        self.pending.push_back(QueuedPrimitive {
            identifier,
            primitive,
        });
        Ok(identifier)
    }

    /**
     * Remove the oldest pending primitive for activation.
     */
    pub(super) fn pop(&mut self) -> Option<QueuedPrimitive<'execution>> {
        self.pending.pop_front()
    }

    /**
     * Return the number of primitives awaiting activation.
     */
    pub(super) fn len(&self) -> usize {
        self.pending.len()
    }

    /**
     * Discard pending primitives without affecting the active primitive or identifier counter.
     */
    pub(super) fn clear(&mut self) {
        self.pending.clear();
    }
}
