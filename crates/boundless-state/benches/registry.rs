use boundless_state::Registry;
use std::hint::black_box;
use std::time::Instant;

/**
 * Measure registry registration, typed updates, and changed observer batches.
 */
fn main() {
    for node_count in [100, 1_000, 10_000] {
        let start = Instant::now();
        let registry = Registry::new();
        let mut handles = Vec::with_capacity(node_count);
        for index in 0..node_count {
            handles.push(
                registry
                    .register(&format!("/machine/axes/X{index}/actual"), index as f64)
                    .unwrap(),
            );
        }
        let registration = start.elapsed();

        let observers: Vec<_> = (0..16).map(|_| registry.observer()).collect();
        let start = Instant::now();
        for observer in &observers {
            let snapshot = observer.observe(&["/machine".into()]).unwrap();
            black_box(serde_json::to_vec(&snapshot).unwrap());
        }
        let sixteen_observer_snapshots_and_serialization = start.elapsed();

        let start = Instant::now();
        for (index, handle) in handles.iter().enumerate() {
            let mut transaction = registry.transaction();
            transaction.set(handle, index as f64 + 0.25).unwrap();
            transaction.commit().unwrap();
        }
        let updates = start.elapsed();

        let observer = registry.observer();
        let _ = observer.observe(&["/machine".into()]).unwrap();
        let start = Instant::now();
        for iteration in 0..100 {
            let mut transaction = registry.transaction();
            transaction
                .set(&handles[0], 88.25 + iteration as f64)
                .unwrap();
            transaction.commit().unwrap();
            black_box(observer.poll().unwrap());
        }
        let change_batch = start.elapsed();
        let start = Instant::now();
        for iteration in 0..100 {
            let mut transaction = registry.transaction();
            for handle in &handles[..16] {
                transaction.set(handle, iteration as f64).unwrap();
            }
            transaction.commit().unwrap();
        }
        let multi = start.elapsed();
        let start = Instant::now();
        for observer in &observers {
            let batch = observer.poll().unwrap();
            assert_eq!(batch.payload.len(), node_count);
            black_box(serde_json::to_vec(&batch).unwrap());
        }
        let slow = start.elapsed();
        println!(
            "nodes={node_count} register={registration:?} update_each={updates:?} 100_change_batches={change_batch:?} 100_transactions_of_16={multi:?} 16_snapshots_plus_json={sixteen_observer_snapshots_and_serialization:?} 16_slow_observers_plus_json={slow:?}"
        );
    }
}
