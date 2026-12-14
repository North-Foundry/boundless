use std::{collections::VecDeque, rc::Rc};

use crate::{ExecutionError, MotionPrimitive, PrimitiveId, StreamingError, TimedMovement};

use super::stream_primitive::StreamPrimitive;

pub(super) struct QueuedPrimitive<'execution> {
    pub(super) identifier: PrimitiveId,
    group_id: Option<PrimitiveId>,
    pub(super) primitive: Box<dyn MotionPrimitive + 'execution>,
}

pub(super) struct PrimitiveQueue<'execution> {
    next_id: Option<u64>,
    pending: VecDeque<QueuedPrimitive<'execution>>,
    protected_group: Option<PrimitiveId>,
}

impl<'execution> PrimitiveQueue<'execution> {
    /**
     * Start a queue with deterministic, zero-based identifiers.
     */
    pub(super) fn new() -> Self {
        Self {
            next_id: Some(0),
            pending: VecDeque::new(),
            protected_group: None,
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
            group_id: None,
            primitive,
        });
        Ok(identifier)
    }

    /**
     * Atomically append a finite group and return its assigned primitive identities.
     */
    pub(super) fn push_group(
        &mut self,
        primitives: Vec<Box<dyn MotionPrimitive + 'execution>>,
    ) -> Result<Vec<PrimitiveId>, ExecutionError> {
        let mut next_id = self.next_id;
        let mut identifiers = Vec::with_capacity(primitives.len());
        for _ in &primitives {
            let value = next_id.ok_or(ExecutionError::PrimitiveIdentifiersExhausted)?;
            identifiers.push(PrimitiveId::new(value));
            next_id = value.checked_add(1);
        }

        let group_id = identifiers.first().copied();
        self.pending
            .extend(primitives.into_iter().zip(identifiers.iter().copied()).map(
                |(primitive, identifier)| QueuedPrimitive {
                    identifier,
                    group_id,
                    primitive,
                },
            ));
        self.next_id = next_id;
        Ok(identifiers)
    }

    /**
     * Replace only an ungrouped suffix after all queue storage and IDs are reserved.
     * Give displaced entries back so their destructors cannot run during publication.
     */
    pub(super) fn replace_stream_suffix(
        &mut self,
        retain: usize,
        movements: Vec<Rc<TimedMovement>>,
    ) -> Result<(Vec<PrimitiveId>, Vec<QueuedPrimitive<'execution>>), StreamingError> {
        if retain > self.pending.len()
            || self
                .pending
                .range(retain..)
                .any(|entry| entry.group_id.is_some())
        {
            return Err(StreamingError::Stale);
        }
        let removed_count = self.pending.len() - retain;
        let mut next_id = self.next_id;
        let mut identifiers = Vec::new();
        identifiers
            .try_reserve_exact(movements.len())
            .map_err(|_| StreamingError::Capacity)?;
        for _ in &movements {
            let value = next_id.ok_or(ExecutionError::PrimitiveIdentifiersExhausted)?;
            identifiers.push(PrimitiveId::new(value));
            next_id = value.checked_add(1);
        }
        let mut displaced = Vec::new();
        displaced
            .try_reserve_exact(removed_count)
            .map_err(|_| StreamingError::Capacity)?;
        self.pending
            .try_reserve(movements.len().saturating_sub(removed_count))
            .map_err(|_| StreamingError::Capacity)?;

        let mut staged = Vec::new();
        staged
            .try_reserve_exact(movements.len())
            .map_err(|_| StreamingError::Capacity)?;
        staged.extend(movements.into_iter().zip(identifiers.iter().copied()).map(
            |(movement, identifier)| QueuedPrimitive {
                identifier,
                group_id: None,
                primitive: Box::new(StreamPrimitive::new(movement)),
            },
        ));
        while self.pending.len() > retain {
            displaced.push(self.pending.pop_back().expect("suffix entry exists"));
        }
        self.pending.extend(staged);
        self.next_id = next_id;
        Ok((identifiers, displaced))
    }

    /**
     * Inspect pending capabilities and capture names in activation order.
     */
    pub(super) fn entries(&self) -> impl Iterator<Item = &QueuedPrimitive<'execution>> {
        self.pending.iter()
    }

    /**
     * Remove the oldest pending primitive for activation.
     */
    pub(super) fn pop(&mut self) -> Option<QueuedPrimitive<'execution>> {
        let queued = self.pending.pop_front()?;
        if let Some(group_id) = queued.group_id {
            self.protected_group = self
                .pending
                .front()
                .filter(|pending| pending.group_id == Some(group_id))
                .map(|_| group_id);
        }
        Some(queued)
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
    pub(super) fn clear_pending(&mut self) {
        if let Some(group_id) = self.protected_group {
            while self
                .pending
                .back()
                .is_some_and(|queued| queued.group_id != Some(group_id))
            {
                self.pending.pop_back();
            }
        } else {
            self.pending.clear();
        }
    }

    /**
     * Discard every pending primitive and remove any protected-group state.
     */
    pub(super) fn clear_all(&mut self) {
        self.pending.clear();
        self.protected_group = None;
    }
}

#[cfg(test)]
mod tests {
    use std::{rc::Rc, time::Duration};

    use crate::{
        AxisSpace, ExecutionContext, ExecutionError, LinearPath, MotionPrimitive, PrimitiveError,
        PrimitiveResult, StreamingError, TimedMovement,
    };

    use super::PrimitiveQueue;

    struct Noop;

    impl MotionPrimitive for Noop {
        /**
         * Identify the inert primitive used for ID reservation.
         */
        fn name(&self) -> &str {
            "queue test noop"
        }

        /**
         * Complete without consuming logical time.
         */
        fn tick(
            &mut self,
            _context: &mut ExecutionContext<'_>,
            _available_time: Duration,
        ) -> Result<PrimitiveResult, PrimitiveError> {
            Ok(PrimitiveResult::completed(Duration::ZERO))
        }
    }

    /**
     * Exhaust the final representable identity and ensure failed group
     * reservation leaves both the pending queue and identifier counter intact.
     */
    #[test]
    fn identifier_exhaustion_keeps_group_enqueue_atomic() {
        let mut queue = PrimitiveQueue::new();
        queue.next_id = Some(u64::MAX);
        let failure = queue.push_group(vec![Box::new(Noop), Box::new(Noop)]);
        assert!(matches!(
            failure,
            Err(crate::ExecutionError::PrimitiveIdentifiersExhausted)
        ));
        assert_eq!(queue.len(), 0);

        let last = queue.push(Box::new(Noop)).unwrap();
        assert_eq!(last.value(), u64::MAX);
        assert!(matches!(
            queue.push(Box::new(Noop)),
            Err(crate::ExecutionError::PrimitiveIdentifiersExhausted)
        ));
        queue.clear_pending();
        assert_eq!(queue.len(), 0);
        assert!(matches!(
            queue.push_group(vec![Box::new(Noop)]),
            Err(crate::ExecutionError::PrimitiveIdentifiersExhausted)
        ));
    }

    /**
     * Fail after staging the last valid ID and leave the old suffix executable.
     */
    #[test]
    fn identifier_exhaustion_keeps_stream_replacement_atomic() {
        let axes = AxisSpace::builder().linear("X").build().unwrap();
        let path =
            LinearPath::new(axes.position([0.]).unwrap(), axes.position([1.]).unwrap()).unwrap();
        let movement = Rc::new(TimedMovement::new(path, Duration::from_secs(1)).unwrap());
        let mut queue = PrimitiveQueue::new();
        let old_id = queue.push(Box::new(Noop)).unwrap();
        queue.next_id = Some(u64::MAX);

        assert!(matches!(
            queue.replace_stream_suffix(0, vec![movement.clone(), movement.clone()]),
            Err(StreamingError::Execution(
                ExecutionError::PrimitiveIdentifiersExhausted
            ))
        ));
        assert_eq!(queue.len(), 1);
        assert_eq!(queue.entries().next().unwrap().identifier, old_id);

        let (ids, displaced) = queue.replace_stream_suffix(0, vec![movement]).unwrap();
        assert_eq!(ids[0].value(), u64::MAX);
        assert_eq!(displaced[0].identifier, old_id);
        assert_eq!(queue.pop().unwrap().identifier, ids[0]);
    }
}
