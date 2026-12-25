//! Controller shutdown acknowledgement and terminal fault tests.

use super::recording_machine::{DEADLINE, ShutdownGate, invoke, machine, start_long_program, wait};
use boundless_cnc::ShutdownError;
use boundless_primitives::VirtualBus;
use crossbeam_channel::{RecvTimeoutError, bounded};
use std::{sync::atomic::Ordering, thread, time::Duration};

/**
 * Shutdown returns unit, brakes active motion, and waits until Bus::shutdown
 * finishes rather than merely queuing shutdown or invoking the bus hook.
 */
#[test]
fn shutdown_waits_for_the_bus_shutdown_call_to_return() {
    let (entered, entered_receiver) = bounded(1);
    let (release, release_receiver) = bounded(1);
    let machine = machine(
        VirtualBus::default(),
        Some(ShutdownGate {
            entered,
            release: release_receiver,
        }),
    );
    start_long_program(&machine.cnc);
    let cnc = machine.cnc.clone();
    let (returned, completion) = bounded(1);
    let worker = thread::spawn(move || {
        let (): () = cnc.shutdown();
        let _ = returned.send(());
    });
    let final_commands = entered_receiver.recv_timeout(DEADLINE).unwrap();
    assert!(final_commands.iter().all(|command| command.velocity == 0.));
    assert!(
        !machine
            .observations
            .shutdown_complete
            .load(Ordering::SeqCst)
    );
    assert!(matches!(
        completion.recv_timeout(Duration::from_millis(25)),
        Err(RecvTimeoutError::Timeout)
    ));
    release.send(()).unwrap();
    completion.recv_timeout(DEADLINE).unwrap();
    worker.join().unwrap();
    assert!(
        machine
            .observations
            .shutdown_complete
            .load(Ordering::SeqCst)
    );
    assert!(machine.observations.shutdown_calls.load(Ordering::SeqCst) >= 1);
    let state = machine.cnc.registry();
    assert_eq!(state.read("/cnc/execution").unwrap(), "stopped");
    assert!(state.read("/cnc/active").unwrap().is_null());
    for command in [
        "play",
        "pause",
        "stop",
        "download",
        "mode/auto",
        "mode/manual",
        "mode/mdi",
    ] {
        assert_eq!(
            state.read(&format!("/cnc/commands/{command}")).unwrap(),
            false
        );
    }
}

/**
 * A drive fault still reaches the required shutdown hook, and explicit shutdown
 * joins the finished owner without waiting for another cyclic exchange.
 */
#[test]
fn drive_fault_shuts_down_the_bus_and_allows_joining() {
    let machine = machine(VirtualBus::with_fault(4, 0), None);
    wait(&machine.cnc, "bus shutdown after drive fault", || {
        machine
            .observations
            .shutdown_complete
            .load(Ordering::SeqCst)
    });
    let expected = Err(ShutdownError::Motion("DRIVE_FAULT"));
    assert_eq!(invoke(&machine.cnc, |cnc| cnc.try_shutdown()), expected);
    assert_eq!(machine.cnc.try_shutdown(), expected);
    assert!(machine.observations.shutdown_calls.load(Ordering::SeqCst) >= 1);
    let state = machine.cnc.registry();
    assert_eq!(state.read("/cnc/execution").unwrap(), "faulted");
    assert_eq!(state.read("/cnc/fault").unwrap(), "DRIVE_FAULT");
    assert_eq!(state.read("/cnc/commands/download").unwrap(), false);
}
