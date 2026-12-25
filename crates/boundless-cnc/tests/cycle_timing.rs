use std::{sync::mpsc::sync_channel, time::Duration};

use boundless_cnc::{Axis, Configuration, Controller, Limits};
use boundless_primitives::VirtualBus;

/**
 * Observe ordered timing boundaries from the cyclic worker through the public constructor.
 */
#[test]
fn timing_observer_receives_completed_exchange_boundaries() {
    let (sender, samples) = sync_channel(2);
    let controller = Controller::builder(
        Configuration {
            id: "timing".into(),
            axes: vec![Axis {
                id: "X".into(),
                initial: 0.,
            }],
            limits: Limits {
                velocity: 50.,
                acceleration: 400.,
                jerk: 8_000.,
                cycle: Duration::from_millis(1),
            },
        },
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .cycle_timing(move |tick| {
        let _ = sender.try_send(tick);
    })
    .build()
    .unwrap();
    let first = samples.recv_timeout(Duration::from_secs(2));
    let second = samples.recv_timeout(Duration::from_secs(2));
    controller.try_shutdown().unwrap();
    let first = first.unwrap();
    let second = second.unwrap();

    for tick in [first, second] {
        assert!(tick.sleep_started <= tick.woke);
        assert!(tick.woke <= tick.exchange_started);
        assert!(tick.exchange_started <= tick.finished);
    }
    assert!(first.finished <= second.sleep_started);
    assert!(first.deadline < second.deadline);
}
