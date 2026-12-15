# Performance policy

Boundless performance work balances correctness, predictability, safety,
numerical robustness, extensibility, and maintainability. Raw speed is valuable,
but it is not the only concern.

## Correctness first

A faster implementation is valid only when it preserves required mathematical
and observable behavior, including diagnostics, precision, ordering, validation,
and lifecycle contracts. A benchmark result never overrides a correctness failure.

## Predictable execution

Prefer bounded, predictable execution costs over changes that improve the average
while introducing unacceptable latency spikes. Tail latency, execution-budget
overruns, and allocation behavior are first-class observations alongside
throughput.

## Measurement before claims

Never describe a change as faster without evidence. When a change touches
interpolation, motion execution, validation, profile sampling, planning, or
allocation behavior, add or extend a crate-owned benchmark under
`crates/<crate>/benches/performance/<name>/` with its matching `.blb` definition
and use the Git-aware runner for historical comparisons.

State the operations, parameters, units, logical tick, and execution budget so a
measurement can be reproduced and compared. Use the shared timing, allocation
and metric primitives from `boundless-benchmark`, deriving warm-up, iterations,
repetitions, adaptive sampling limits and tolerances through `ExternalRequest`
and `SamplingPlan` rather than hardcoding them. Do not apply adaptive sampling
to deterministic allocation/memory counts. Pairwise comparisons should use the
runner's sequential forward/reverse order balancing. Dirty snapshots are
invalid and must never support official performance claims; true replay
restores recorded implementation and toolkit commits instead of substituting
current sources.

## Hot-path benchmarking

Benchmarks must measure the actual public API path, not a duplicate
implementation. For executor work, prepare fixtures before timing, initialize
the active primitive, verify that the executor is running, and perform
correctness checks outside the timed section. Never benchmark a completed
executor and label it interpolation.

## Planning versus execution

Move invariant work out of the execution hot path when it is mathematically and
architecturally valid. Do not add benchmark-specific branches to the kernel or
weaken contracts to obtain favorable measurements.

## Allocation awareness

Avoid unnecessary allocations in execution paths where a predictable allocation
free alternative is possible. Zero allocation is a design target for suitable
paths, not a requirement imposed retroactively on existing code. Allocation
instrumentation is isolated from latency measurement.

Mathematical solver selection follows the same policy. Measure isolated solves,
complete inverse kinematics and continuous trajectories separately. A lower
mean time does not justify changing the default when another implementation is
more robust for ill-conditioned or rank-deficient systems. Do not describe a
mathematical benchmark as a hard real-time guarantee.

The prepared inverse lifecycle separates allocation from repeated execution.
Preparation may allocate workspace, mathematical storage, target handles and
output buffers. `solve_into`, compatible target-handle replacement and
compatible seed updates are measured as zero-allocation operations for the
tested first-party models and all three mathematical solvers. The
convenience `solve` path performs preparation and is documented as allocating.

Contour measurements keep the phases distinct: geometry workloads time the
selected planning, construction, validation, projection or reusable-buffer
sampling operation; contour planning times geometry planning plus constrained
motion planning; curved execution prepares the plan and running executor before
timing and measures a tick that crosses from the first movement into the next.
Consequently, that execution result says nothing about path-planning cost.
Workload correctness checks run outside timing. See
[benchmarking.md](benchmarking.md#contour-workloads) and
[path-planning.md](path-planning.md).

## Prepared cyclic execution

Planning, queue construction, executor preparation, and creation of a
`MovementBuffer` belong before the interpolation cycle. The public
tick_prepared operation and all PreparedStep observations have deterministic
zero-allocation and zero-deallocation checks for first-party standard timed
movements and dwells. Prepare reserves event, proposal, diagnostic, name and
retirement capacity. Event, retirement and transition limits stop before invocation.
Excess waypoints fault before commitment.

Zero heap activity does not prove bounded work or a deadline guarantee.
Caller-specified transition and proposal capacities bound standard transition
and waypoint work, but custom primitives, validators, paths, profiles, laws,
schedulers, fieldbus stacks and operating systems remain outside that proof.
Latency is measured separately from allocation counters. The paired workloads include owned output destruction.
They measure retirement drains separately. See [prepared-execution.md](prepared-execution.md).

Position-limit preparation retains one terminal violation rather than two full
diagnostics per configured bound. This removed the reproduced twelve-axis
large-pool regression while preserving the successful ordered coordinate scan
and zero-allocation rejection. The compact representation still scales with the
longest bounded axis name and optional custom-unit symbol. High-axis workloads
retain checked workspace and coordinate traffic. See the
[execution performance report](../../EXECUTION_PERFORMANCE_REPORT.md).

## Historical reproducibility

Preserve meaningful checkpoints for major performance-related changes. A
checkpoint should identify an equivalent workload, measurement boundary, and
correctness expectation. Prefer full immutable commit identifiers and compare
revisions on the same machine during the same orchestration run.

## Regression discipline

A meaningful regression requires investigation and an explicit documented
justification before acceptance. Separate timing noise from deterministic
regressions such as a new allocation. Correctness failures always block.
Performance policy on shared runners defaults to warning-only.

Do not remove validation, snapshots, diagnostics, or numerical safeguards merely
to obtain better benchmark numbers.

## Accepted trade-offs

A change may deliberately trade compile time, binary size, or memory for runtime
predictability when the benefit is measured and the trade-off is documented.
Pre-release API evolution must not be constrained by historical benchmark
convenience; compatibility adapters belong inside the benchmark infrastructure,
never in production.


## Ownership and memory scaling

A geometric plan retains the programmed blocks, effective segments, source
indices and corner decisions. This allows retrospective inspection after
trimming. Clones share immutable curve data and local displacement slices.
Ordinary executable lines retain only the two endpoints. Timed movements own
their path and profile, while a motion plan also keeps cumulative times,
boundary speeds and sources. Opt-in diagnostic vectors are sized from the
known segment count and returned separately. A caller can release the
geometric plan or report after use. Simulation sample history belongs to
the trace and is independent of the executor queue.

For N blocks in D axes, one local replacement per corner produces at most
2N−1 segments. Standard local geometry and preparation cost O(ND) with
linear storage at fixed D. A constant-time reachability query gives O(N)
propagation. External callbacks need their own bounds. Group insertion
allocates queue storage and primitive identities. The owned tick may allocate
for proposals, snapshots and events. Group protection alone does not bound
transitions. Prepared execution supplies an explicit transition limit and
reserves storage for the verified standard cases. Neither API establishes a
hardware deadline.
