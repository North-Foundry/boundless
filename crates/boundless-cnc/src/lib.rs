/*!
 * Headless CNC controller for one active program at a time.
 *
 * [`Controller`] selects an AUTO or MDI program, runs it through the motion
 * runtime and owns cyclic exchanges with the supplied HAL [`Bus`].
 * Use [`Controller::registry`] to read feedback, execution state and command
 * availability from another thread or an application adapter.
 *
 * This example prepares and selects an AUTO program on a virtual machine.
 *
 * ```
 * use boundless_cnc::{Axis, Configuration, Controller, Limits, Mode, MotionConfig};
 * use boundless_sim::VirtualBus;
 * use std::time::Duration;
 *
 * let cnc = Controller::builder(
 *     Configuration {
 *         id: "virtual-x".into(),
 *         axes: vec![Axis { id: "X".into(), initial: 0.0 }],
 *         limits: Limits {
 *             velocity: 40.0,
 *             acceleration: 400.0,
 *             jerk: 8_000.0,
 *             cycle: Duration::from_millis(1),
 *         },
 *     },
 *     VirtualBus::default(),
 *     MotionConfig::default(),
 * ).dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
 *   .build().unwrap();
 * let program = cnc.compile("G90 G01 X5 F600".into()).unwrap();
 * cnc.download_auto("user/example.bl".into(), program).unwrap();
 * cnc.mode(Mode::Auto).unwrap();
 * assert_eq!(cnc.registry().read("/cnc/execution").unwrap(), "ready");
 * cnc.try_shutdown().unwrap();
 * ```
 */
#![forbid(unsafe_code)]
#![deny(missing_docs)]
mod actor;
mod controller;
mod cycle;
mod machine;
mod motion_source;
mod process;
#[cfg(feature = "process-timing")]
pub mod process_timing;
mod producer;
mod program;
mod publication;
pub use process::{ProcessStatus, ProcessValue};
mod ramp;
mod velocity_stream;
pub use boundless_hal::{
    Axis, Bus, Channels, DriveFault, DriveState, Feedback, ProcessInputs, ProcessLayout,
    ProcessOutputs, Setpoint,
};
pub use boundless_runtime::{Diagnostic, Limits};
pub use boundless_scheduling::{
    CycleScheduler, PortableScheduler, RealtimePolicy, RealtimeScheduler, SchedulingError,
    SchedulingStatus,
};
pub use controller::{Controller, ControllerBuilder, MotionConfig, ReactiveCommands, StartInputs};
pub use cycle::operations::OperationStatus;
pub use cycle::timing::CycleTiming;
pub use machine::OperatingMode as Mode;
pub use machine::{Configuration, Error, Execution, OperatingMode, ShutdownError};
pub use motion_source::{
    AxisOwnership, AxisOwnershipError, Composite, CycleContext, MotionOutput, MotionSource,
};
pub use program::Prepared;
pub use velocity_stream::VelocityStream;

// The isolated runner links this crate as a dependency. Keep the private
// execution types behind one workload entry point, outside controller startup.
#[doc(hidden)]
#[path = "../benches/performance/composite_motion/workload.rs"]
pub mod composite_workload;

#[doc(hidden)]
#[path = "../benches/performance/reactive_path/workload.rs"]
pub mod reactive_path_workload;

#[doc(hidden)]
#[path = "../benches/performance/reactive_polyline/workload.rs"]
pub mod polyline_workload;

#[doc(hidden)]
#[path = "../benches/performance/reactive_circular_path/workload.rs"]
pub mod reactive_circular_path_workload;

#[doc(hidden)]
#[path = "../benches/performance/reactive_geometric_path/workload.rs"]
pub mod reactive_geometric_path_workload;

#[doc(hidden)]
#[path = "../benches/performance/cyclic_control/workload.rs"]
pub mod cyclic_control_workload;

#[doc(hidden)]
#[path = "../benches/performance/external_control/workload.rs"]
pub mod external_control_workload;

#[doc(hidden)]
#[path = "../benches/performance/timed_traversal/workload.rs"]
pub mod timed_traversal_workload;

#[doc(hidden)]
#[path = "../benches/performance/reactive_sequence/workload.rs"]
pub mod reactive_sequence_workload;

#[doc(hidden)]
#[path = "../benches/performance/periodic_retraction/workload.rs"]
pub mod periodic_retraction_workload;

#[doc(hidden)]
#[path = "../benches/performance/partial_retraction/workload.rs"]
pub mod partial_retraction_workload;

#[doc(hidden)]
#[path = "../benches/performance/mixed_operations/workload.rs"]
pub mod mixed_operations_workload;
