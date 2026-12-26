use std::sync::Arc;

use boundless_standard::dialects::standard;
use boundless_vm::{StopReason, VmConfig};

use crate::{Runtime, context::Context};

/**
 * Host backpressure preserves the uncommitted call, arguments, and all state.
 */
#[test]
fn blocked_dispatch_is_atomic_and_retry_does_not_duplicate() {
    let program = Arc::new(
        Runtime::new(&["X".into()], standard)
            .unwrap()
            .compile("G91\nG01 X1 F60\nX2 F120\nG90\nX9")
            .unwrap(),
    );
    assert_eq!(program.linked.import_count(), 1);
    let mut vm = program.linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context =
        Context::new(Arc::clone(&program), program.axes.position([0.0]).unwrap()).unwrap();
    assert_eq!(
        vm.run(100, &mut context).unwrap().reason,
        StopReason::HostWouldBlock
    );
    let counter = vm.program_counter();
    let stack = vm.stack().to_vec();
    let position = context.modal.position.clone();
    let feed = context.modal.feed;
    let mode = context.modal.mode;
    for _ in 0..10 {
        let outcome = vm.run(100, &mut context).unwrap();
        assert_eq!(outcome.reason, StopReason::HostWouldBlock);
        assert_eq!(outcome.executed_instructions, 0);
        assert_eq!(vm.program_counter(), counter);
        assert_eq!(vm.stack(), stack);
        assert_eq!(context.modal.position, position);
        assert_eq!(context.modal.feed, feed);
        assert_eq!(context.modal.mode, mode);
    }
    let mut endpoints = Vec::new();
    loop {
        context
            .admit(|block| {
                endpoints.push(block.geometry().endpoints().1.as_slice()[0]);
                Ok(())
            })
            .unwrap();
        if vm.run(100, &mut context).unwrap().reason == StopReason::Halted {
            context
                .admit(|block| {
                    endpoints.push(block.geometry().endpoints().1.as_slice()[0]);
                    Ok(())
                })
                .unwrap();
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
    let program = Arc::new(
        Runtime::new(&["X".into()], standard)
            .unwrap()
            .compile(&source)
            .unwrap(),
    );
    for budget in [1, 2, 7, 128] {
        let mut vm = program.linked.virtual_machine(VmConfig::default()).unwrap();
        let mut context =
            Context::new(Arc::clone(&program), program.axes.position([0.0]).unwrap()).unwrap();
        let mut accepted = 0;
        loop {
            let outcome = vm.run(budget, &mut context).unwrap();
            context
                .admit(|block| {
                    accepted += 1;
                    assert_eq!(
                        block.geometry().endpoints().0.as_slice(),
                        &[(accepted - 1) as f64 / 4.0]
                    );
                    assert_eq!(
                        block.geometry().endpoints().1.as_slice(),
                        &[accepted as f64 / 4.0]
                    );
                    Ok(())
                })
                .unwrap();
            if outcome.reason == StopReason::Halted {
                break;
            }
        }
        assert_eq!(accepted, 1000);
    }
}

use crate::{InstructionContext, RuntimeError};
use boundless_gcode::{Arguments, Dialect, Instruction, InstructionDefinition, InstructionError};
use boundless_sdk::{
    DistanceMode, FeedRate,
    motion_context::MotionContext,
    state::{Access, Component, StateDefinition, WritePolicy},
};

const COUNT: &str = "/test/count";

struct CountMove(InstructionDefinition);

impl Instruction<InstructionContext> for CountMove {
    /** Expose one proprietary movement. */
    fn definition(&self) -> &InstructionDefinition {
        &self.0
    }

    /** Request both capabilities from an independent application provider. */
    fn declare_states(&self, component: &mut Component) {
        component.require_read_write::<u32>(COUNT);
    }

    /** Stage a counter, both modal fields and an endpoint together. */
    fn execute(&self, _: &Arguments, ctx: &mut InstructionContext) -> Result<(), InstructionError> {
        let value = ctx.read::<u32>(COUNT)? + 1;
        ctx.write(COUNT, value)?;
        let feed = FeedRate::millimeters_per_second(2.).unwrap();
        ctx.set_distance_mode(DistanceMode::Incremental);
        ctx.set_feed_rate(Some(feed));
        let target = ctx
            .programmed_position()
            .axis_space()
            .position([f64::from(value)])
            .unwrap();
        ctx.submit_linear(target, feed).unwrap();
        Ok(())
    }
}

/** Collect grants before the provider, just as a machine builder can do. */
fn counting(policy: WritePolicy) -> (Runtime, Arc<crate::Program>) {
    let mut setup = Runtime::builder(&["X".into()], |_| {
        Dialect::builder("counter")
            .instruction(CountMove(InstructionDefinition::builder("G8").build()?))
            .build()
    })
    .unwrap();
    setup.allow_read("G8", COUNT).unwrap();
    setup.allow_write("G8", COUNT).unwrap();
    let owner = setup.authority();
    let mut provider = Component::default();
    provider.declare(
        StateDefinition::new(COUNT, 0_u32)
            .write_policy(policy)
            .external_access(Access::ReadOnly),
    );
    setup.add_component(&owner, provider);
    let runtime = setup.link().unwrap();
    let program = Arc::new(runtime.compile("G8\nG8").unwrap());
    (runtime, program)
}

/** The blocked call cannot publish state, advance position or enqueue twice. */
#[test]
fn retry_commits_one_state_change_per_admitted_move() {
    let (runtime, program) = counting(WritePolicy::Anytime);
    let _run = program.environment.enter(&Arc::new(())).unwrap();
    let mut vm = program.linked.virtual_machine(VmConfig::default()).unwrap();
    let mut ctx = Context::new(program.clone(), program.axes.position([0.]).unwrap()).unwrap();
    for _ in 0..10 {
        assert_eq!(
            vm.run(100, &mut ctx).unwrap().reason,
            StopReason::HostWouldBlock
        );
        assert_eq!(runtime.external().read(COUNT).unwrap(), 0);
        assert_eq!(ctx.modal.mode, DistanceMode::Absolute);
        assert!(ctx.modal.feed.is_none());
        assert_eq!(ctx.modal.position.as_slice(), &[0.]);
    }
    let mut endpoints = Vec::new();
    for index in 1..=2 {
        ctx.admit(|block| {
            endpoints.push(block.geometry().endpoints().1.as_slice()[0]);
            Ok(())
        })
        .unwrap();
        assert_eq!(runtime.external().read(COUNT).unwrap(), index);
        assert_eq!(ctx.modal.mode, DistanceMode::Incremental);
        assert!(ctx.modal.feed.is_some());
        if index == 1 {
            assert_eq!(vm.run(100, &mut ctx).unwrap().reason, StopReason::Halted);
        }
    }
    assert_eq!(endpoints, [1., 2.]);
}

/** A refused slot or a late policy failure leaves all programmed fields intact. */
#[test]
fn rejected_admission_discards_the_whole_draft() {
    for policy in [WritePolicy::Anytime, WritePolicy::WhileIdle] {
        let (runtime, program) = counting(policy);
        let _run = program.environment.enter(&Arc::new(())).unwrap();
        assert!(matches!(
            program.environment.enter(&Arc::new(())),
            Err(RuntimeError::Busy)
        ));
        let mut vm = program.linked.virtual_machine(VmConfig::default()).unwrap();
        let mut ctx = Context::new(program.clone(), program.axes.position([0.]).unwrap()).unwrap();
        vm.run(100, &mut ctx).unwrap();
        let result = ctx.admit(|_| {
            if policy == WritePolicy::Anytime {
                Err(RuntimeError::NoProgress)
            } else {
                Ok(())
            }
        });
        match policy {
            WritePolicy::Anytime => assert!(matches!(result, Err(RuntimeError::NoProgress))),
            _ => assert!(
                matches!(result,Err(RuntimeError::Diagnostic(d)) if d.code=="state.invalid_write_phase")
            ),
        }
        assert_eq!(runtime.external().read(COUNT).unwrap(), 0);
        assert_eq!(ctx.modal.mode, DistanceMode::Absolute);
        assert!(ctx.modal.feed.is_none());
        assert_eq!(ctx.modal.position.as_slice(), &[0.]);
    }
}
