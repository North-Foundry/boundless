use std::sync::Arc;

use boundless_primitives::gcode::MotionContext;
use boundless_vm::{StopReason, VmConfig};

use crate::{compile, context::Context};

/**
 * Host backpressure preserves the uncommitted call, arguments, and all state.
 */
#[test]
fn blocked_dispatch_is_atomic_and_retry_does_not_duplicate() {
    let program = Arc::new(compile(&["X".into()], "G91\nG01 X1 F60\nX2 F120\nG90\nX9").unwrap());
    assert_eq!(program.linked.import_count(), 1);
    let mut vm = program.linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = Context::new(Arc::clone(&program), program.axes.position([0.0]).unwrap());
    assert_eq!(
        vm.run(100, &mut context).unwrap().reason,
        StopReason::HostWouldBlock
    );
    let counter = vm.program_counter();
    let stack = vm.stack().to_vec();
    let position = context.programmed_position().clone();
    let feed = context.feed_rate();
    let mode = context.distance_mode();
    for _ in 0..10 {
        let outcome = vm.run(100, &mut context).unwrap();
        assert_eq!(outcome.reason, StopReason::HostWouldBlock);
        assert_eq!(outcome.executed_instructions, 0);
        assert_eq!(vm.program_counter(), counter);
        assert_eq!(vm.stack(), stack);
        assert_eq!(context.programmed_position(), &position);
        assert_eq!(context.feed_rate(), feed);
        assert_eq!(context.distance_mode(), mode);
    }
    let mut endpoints = Vec::new();
    loop {
        if let Some(block) = context.pending.take() {
            endpoints.push(block.geometry().endpoints().1.as_slice()[0]);
        }
        if vm.run(100, &mut context).unwrap().reason == StopReason::Halted {
            if let Some(block) = context.pending.take() {
                endpoints.push(block.geometry().endpoints().1.as_slice()[0]);
            }
            break;
        }
    }
    assert_eq!(endpoints, [1.0, 3.0, 9.0]);
}

/**
 * Every accepted incremental operation appears once for multiple VM budgets.
 */
#[test]
fn linked_host_stress_preserves_fifo_across_budget_partitions() {
    let source = format!("G91\nG01 F60\n{}", "X0.25\n".repeat(1000));
    let program = Arc::new(compile(&["X".into()], &source).unwrap());
    for budget in [1, 2, 7, 128] {
        let mut vm = program.linked.virtual_machine(VmConfig::default()).unwrap();
        let mut context = Context::new(Arc::clone(&program), program.axes.position([0.0]).unwrap());
        let mut accepted = 0;
        loop {
            let outcome = vm.run(budget, &mut context).unwrap();
            if let Some(block) = context.pending.take() {
                accepted += 1;
                assert_eq!(
                    block.geometry().endpoints().0.as_slice(),
                    &[(accepted - 1) as f64 / 4.0]
                );
                assert_eq!(
                    block.geometry().endpoints().1.as_slice(),
                    &[accepted as f64 / 4.0]
                );
            }
            if outcome.reason == StopReason::Halted {
                break;
            }
        }
        assert_eq!(accepted, 1000);
    }
}
