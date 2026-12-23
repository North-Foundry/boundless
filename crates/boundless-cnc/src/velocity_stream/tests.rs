//! Exercise the handoff independently of scheduler timing.

use super::*;
use std::{sync::Barrier, thread};

/**
 * The reader must progress even with the publication lock held indefinitely.
 * Neither repeated values nor invalid values can confuse the freshness window.
 */
#[test]
fn freshness_counts_consumptions_including_the_first() {
    let (mut reader, mailbox) = Reader::channel();
    reader.begin();
    assert!(matches!(mailbox.open(0), Err(Error::Configuration)));
    let tx = mailbox.open(2).unwrap();
    assert!(matches!(mailbox.open(5), Err(Error::Inhibited)));
    let mut target = 42.;
    reader.sample(&mut target);
    assert_eq!(target, 0.);
    for _ in 0..2 {
        tx.publish(-3.).unwrap();
        reader.sample(&mut target);
        assert_eq!(target, -3.);
    }
    assert!(matches!(tx.publish(f64::NAN), Err(Error::Configuration)));
    let guard = mailbox.writer.lock().unwrap();
    reader.sample(&mut target);
    assert_eq!(target, -3.);
    reader.sample(&mut target);
    assert_eq!(target, 0.);
    drop(guard);
    tx.publish(7.).unwrap();
    reader.sample(&mut target);
    assert_eq!(target, 7.);
}

/**
 * An unread slot can outlive a run. Even a late swap from an interrupted
 * publisher must never renew the next generation's target.
 */
#[test]
fn stale_slot_and_synchronous_takeover() {
    let (mut reader, mailbox) = Reader::channel();
    reader.begin();
    let old = mailbox.open(100).unwrap();
    old.publish(3.).unwrap();
    reader.close();
    reader.begin();
    let fresh = mailbox.open(1).unwrap();
    let mut target = 4.;
    reader.sample(&mut target);
    assert_eq!(target, 0.);
    assert!(matches!(old.publish(1.), Err(Error::Inhibited)));
    fresh.publish(8.).unwrap();
    reader.begin();
    target = 5.;
    reader.sample(&mut target);
    assert_eq!(target, 5.);
    assert!(matches!(fresh.publish(1.), Err(Error::Inhibited)));
}

/**
 * Race publishers against the sole reader. A known final publication
 * supersedes every racing write irrespective of the serialization order.
 */
#[test]
fn concurrent_publishers_share_one_latest_value() {
    let (mut reader, mailbox) = Reader::channel();
    reader.begin();
    let tx = mailbox.open(1).unwrap();
    let barrier = Barrier::new(5);
    let mut target = 0.;
    thread::scope(|scope| {
        for value in [1., -2., 3., -4.] {
            let tx = tx.clone();
            let start = &barrier;
            scope.spawn(move || {
                start.wait();
                for _ in 0..10_000 {
                    tx.publish(value).unwrap();
                }
            });
        }
        barrier.wait();
        for _ in 0..10_000 {
            reader.sample(&mut target);
            assert!([0., 1., -2., 3., -4.].contains(&target));
        }
    });
    tx.publish(9.).unwrap();
    reader.sample(&mut target);
    assert_eq!(target, 9.);
    reader.sample(&mut target);
    assert_eq!(target, 0.);
}
