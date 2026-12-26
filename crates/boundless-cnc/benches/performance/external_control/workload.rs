//! External signed demands for simulated exchanges and worker measurements.

use crate::ProcessInputs;

pub use crate::cycle::reactive::control::Scale;

/**
 * Publish one sample on numeric channel zero during the matching exchange.
 */
pub fn signal(image: &mut ProcessInputs, exchange: u64, demand: f64) {
    image.begin(exchange);
    image
        .set_numeric(0, boundless_hal::Sample::Value(demand))
        .unwrap();
}

/**
 * Reserve channel zero before preparing motion or timing signal validation.
 */
pub fn image() -> ProcessInputs {
    ProcessInputs::new(crate::Channels {
        numeric: 1,
        ..Default::default()
    })
    .unwrap()
}

/**
 * Repeatable signed noise indexed by exchange, independent of call order.
 * Use the high bits of a SplitMix64 output to generate a binary fraction.
 */
pub fn noise(exchange: u64) -> f64 {
    let mut bits = exchange.wrapping_mul(0x9e3779b97f4a7c15);
    bits = (bits ^ (bits >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    bits = (bits ^ (bits >> 27)).wrapping_mul(0x94d049bb133111eb);
    (((bits ^ (bits >> 31)) >> 11) as f64) * (2. / ((1u64 << 53) as f64)) - 1.
}

use crate::{
    Axis, Bus, Composite, CycleScheduler, CycleTiming, DriveFault, DriveState, Feedback, Setpoint,
    cycle::{Action, MotionExecution, Owner, Sample, drive, reactive::Reactive},
    reactive_circular_path_workload::{LIMITS, axes},
    reactive_geometric_path_workload::{geometry, source},
};
use boundless_runtime::ReactiveGeometricPath;
use crossbeam_channel::{Sender, bounded};
use std::time::Duration;

#[path = "response.rs"]
pub mod response;

pub const END: usize = 520;
const FLIP: usize = 85;

/**
 * Reverse during circular travel and return to forward travel later.
 */
fn timed_signal(exchange: u64) -> f64 {
    if (FLIP as u64..220).contains(&exchange) {
        -1.
    } else {
        1.
    }
}

/**
 * Measure the simulated image and its required channel validation separately.
 */
pub fn signal_tick(image: &mut ProcessInputs, exchange: u64) -> f64 {
    signal(image, exchange, timed_signal(exchange));
    let image = std::hint::black_box(image);
    assert_eq!(image.exchange(), exchange);
    image.numeric(0).unwrap().value().unwrap()
}

/**
 * Echo setpoints without transport delay or following error. Only the
 * initial activation uses the action channel. Disconnect outside timing.
 */
struct Mirror<I, F> {
    sender: Option<Sender<Action<I>>>,
    end: u64,
    image: F,
}

impl<I: Send + 'static, F: FnMut(u64) -> f64 + Send + 'static> Bus for Mirror<I, F> {
    /**
     * All three simulated drives start at rest at zero.
     */
    fn initialize(
        &mut self,
        _: &[Axis],
        _: Duration,
        feedback: &mut [Feedback],
    ) -> Result<(), DriveFault> {
        for drive in feedback {
            drive.state = DriveState::Enabled;
        }
        Ok(())
    }

    /**
     * Mirror the previous batch into the measured drive image.
     */
    fn exchange(
        &mut self,
        commands: &[Setpoint],
        _: &crate::ProcessOutputs,
        feedback: &mut [Feedback],
        inputs: &mut crate::ProcessInputs,
    ) -> Result<(), DriveFault> {
        for (drive, point) in feedback.iter_mut().zip(commands) {
            drive.position = point.position;
            drive.velocity = point.velocity;
        }
        let exchange = inputs.exchange();
        if exchange == self.end + 1 {
            self.sender = None;
        }
        inputs.set_numeric(0, boundless_hal::Sample::Value((self.image)(exchange)))?;
        Ok(())
    }

    /**
     * Reserve the demand channel before the first exchange.
     */
    fn layout(&self) -> crate::ProcessLayout {
        crate::ProcessLayout {
            inputs: crate::Channels {
                numeric: 1,
                ..Default::default()
            },
            ..Default::default()
        }
    }

    /**
     * Simulated drives have no resources to disable.
     */
    fn shutdown(&mut self) {}
}

/**
 * Prepare storage outside the measured interval. Diagnostics use the
 * untimed specialization and their own bounded, preallocated trace.
 */
pub(crate) fn run<const TIMED: bool, E: MotionExecution>(
    source: E,
    start: E::Start,
    period: Duration,
    end: usize,
    image: impl FnMut(u64) -> f64 + Send + 'static,
    scheduler: impl CycleScheduler,
    observe: impl FnMut(CycleTiming),
) where
    E::Start: Send + 'static,
{
    let (sender, actions) = bounded(1);
    sender.try_send(Action::Start(start)).unwrap();
    let mut bus = Owner(Mirror {
        sender: Some(sender),
        end: end as u64,
        image,
    });
    let sample = bus.initialize(&axes(), period).unwrap();
    let (reports, _trace) = bounded(64);
    drive::<TIMED, _>(
        bus, sample, 3, period, source, actions, reports, None, scheduler, observe,
    )
    .unwrap();
}

/**
 * Prepare the same stationary origin that the mirror bus will report.
 */
pub(crate) fn initial() -> Sample {
    let mut sample = Sample {
        inputs: image(),
        ..Default::default()
    };
    for drive in &mut sample.feedback[..3] {
        drive.state = DriveState::Enabled;
    }
    sample
}

/**
 * Time the real worker, with no scalar recording inside its measured window.
 */
pub fn trial(composed: bool, scheduler: impl CycleScheduler, observe: impl FnMut(CycleTiming)) {
    let sample = initial();
    let scale = Scale::new(1., 0.75).unwrap();
    let path = source(10, &axes(), &sample)
        .with_control(0, move |value, _| scale.velocity(value))
        .unwrap();
    if composed {
        let peer = Reactive::new(2, 3, LIMITS, &sample).unwrap();
        let pair = Composite::new(path, peer, &sample.command[..3], |a, b| {
            a.indices().eq([0, 1]) && b.indices().eq([2])
        })
        .unwrap();
        run::<true, _>(
            pair,
            (Some(()), Some(0.5)),
            LIMITS.cycle,
            END,
            timed_signal,
            scheduler,
            observe,
        );
    } else {
        run::<true, _>(
            path,
            (),
            LIMITS.cycle,
            END,
            timed_signal,
            scheduler,
            observe,
        );
    }
}

/**
 * Locate actual preparation ticks for the sign request, ongoing braking
 * and first opposite motion. All three must occur inside the same arc.
 */
pub fn phases() -> [usize; 3] {
    let (elements, limits) = geometry(10);
    let mut path = ReactiveGeometricPath::new(elements, &limits).unwrap();
    let scale = Scale::new(1., 0.75).unwrap();
    let mut image = image();
    for tick in 1..220 {
        let previous = path.state();
        let target = scale
            .velocity(signal_tick(&mut image, tick as u64))
            .unwrap();
        let state = path.tick(target, LIMITS.cycle).unwrap();
        if tick >= FLIP {
            assert_eq!(path.active_element(), 8);
            if state.velocity < 0. {
                assert!(tick > FLIP + 2);
                return [FLIP, (FLIP + tick) / 2, tick];
            }
            assert!(state.velocity < previous.velocity);
        }
    }
    panic!("expected reversal before the second sign change");
}
