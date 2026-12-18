# Boundless cyclic scheduling

A `CycleScheduler` prepares one dedicated worker thread and waits for monotonic
deadlines on that thread. The caller owns the schedule and handles overruns.
The backend owns the operating system policy and the deadline wait.

Move the scheduler to the worker before calling `prepare`. Check the
returned policy and any fallback before proceeding. Then call `wait_until`
on the same thread for each deadline. Use `Box<dyn CycleScheduler>` to
choose a backend at runtime.

| Backend | Preparation | Wait |
| --- | --- | --- |
| `PortableScheduler` | Inherited OS scheduling | Standard thread sleep |
| macOS native | Mach time constraint policy (soft real-time) | Absolute Mach deadline |
| Linux native | FIFO policy on the calling thread | Absolute monotonic clock sleep |

`RealtimeScheduler` accepts a startup policy, FIFO priority and Mach
computation budget. `BestEffort` reports a fallback to portable scheduling when
native preparation fails. `Required` returns the native error. Invalid
configuration fails in either mode. Runtime wait errors are returned to the caller.

Linux FIFO availability depends on system configuration and process scheduling
permissions. Applying FIFO does not establish that the kernel uses PREEMPT_RT
or that all cycles meet their deadline. Measure deadline behavior on the
target machine with its intended workload.
