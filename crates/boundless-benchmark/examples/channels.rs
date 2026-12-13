//! Compare validated owned and prepared ticks for continuous CNC channels.

use std::time::{Duration, Instant};

use boundless_sdk::prelude::*;
use boundless_standard::{
    PositionLimitValidator, SCurveMotionLaw, TimedMovementPrimitive, TrapezoidalProfileGenerator,
};

const AXIS_COUNT: usize = 12;
const MOVEMENT_COUNT: usize = 512;
const CYCLE: Duration = Duration::from_millis(1);
const UNIFORM_DURATION: Duration = Duration::from_secs(2);
const WARMUP_TICKS: usize = 1_000;
const BATCH_SIZE: usize = 100;
const DEFAULT_TICKS: usize = 100_000;
const DEFAULT_CHANNELS: &[usize] = &[1, 4, 16];

type ExampleResult<T> = std::result::Result<T, Box<dyn std::error::Error>>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Law {
    Uniform,
    Trapezoidal,
    SCurve,
}

impl Law {
    /**
     * Return the stable command-line and CSV label for this motion law.
     */
    fn label(self) -> &'static str {
        match self {
            Self::Uniform => "uniform",
            Self::Trapezoidal => "trapezoidal",
            Self::SCurve => "s_curve",
        }
    }
}

struct Channel {
    executor: MotionExecutor<'static>,
    queued_duration: Duration,
}

#[derive(Clone, Copy)]
enum Interface {
    Owned,
    Prepared,
}

impl Interface {
    /**
     * Return the stable interface label for report rows.
     */
    fn label(self) -> &'static str {
        match self {
            Self::Owned => "owned",
            Self::Prepared => "prepared",
        }
    }
}

#[derive(Debug)]
struct Summary {
    digest: u64,
    events: usize,
    starts: usize,
    completions: usize,
    velocity_samples: usize,
    batch_ns_per_tick: Vec<f64>,
    elapsed: Duration,
}

fn main() -> ExampleResult<()> {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let output_path = arguments
        .first()
        .map(String::as_str)
        .unwrap_or("/private/tmp/channels-before.csv");
    let ticks_per_channel = arguments
        .get(1)
        .map(|value| value.parse::<usize>())
        .transpose()?
        .unwrap_or(DEFAULT_TICKS);
    let channel_counts = arguments
        .get(2)
        .map(|value| {
            value
                .split(',')
                .map(str::parse::<usize>)
                .collect::<std::result::Result<Vec<_>, _>>()
        })
        .transpose()?
        .unwrap_or_else(|| DEFAULT_CHANNELS.to_vec());
    validate_arguments(ticks_per_channel, &channel_counts)?;

    let required_ticks = ticks_per_channel
        .checked_add(WARMUP_TICKS)
        .ok_or("tick count overflowed")?;
    let required_duration = duration_for_ticks(required_ticks)?;
    let mut csv = String::from(
        "law,interface,axes,channels,ticks_per_channel,total_ticks,cycle_ns,median_batch_ns_per_tick,p95_batch_ns_per_tick,p99_batch_ns_per_tick,max_batch_ns_per_tick,ticks_per_second,logical_seconds_per_channel,wall_seconds,observation_digest,event_count,primitive_starts,primitive_completions,velocity_samples\n",
    );

    for channel_count in channel_counts {
        for law in [Law::Uniform, Law::Trapezoidal, Law::SCurve] {
            let owned = measure(
                law,
                Interface::Owned,
                channel_count,
                required_duration,
                ticks_per_channel,
            )?;
            let prepared = measure(
                law,
                Interface::Prepared,
                channel_count,
                required_duration,
                ticks_per_channel,
            )?;
            if owned.digest != prepared.digest
                || owned.events != prepared.events
                || owned.starts != prepared.starts
                || owned.completions != prepared.completions
                || owned.velocity_samples != prepared.velocity_samples
            {
                return Err(format!(
                    "owned and prepared {law:?} observations differ for {channel_count} channels: owned {owned:?}, prepared {prepared:?}"
                )
                .into());
            }
            append_row(
                &mut csv,
                law,
                Interface::Owned,
                channel_count,
                ticks_per_channel,
                &owned,
            );
            append_row(
                &mut csv,
                law,
                Interface::Prepared,
                channel_count,
                ticks_per_channel,
                &prepared,
            );
            println!(
                "{} axes, {channel_count} channel(s), {}: owned {:.1} ns/tick, prepared {:.1} ns/tick; matched digest {:016x}, {} events",
                AXIS_COUNT,
                law.label(),
                percentile(&owned.batch_ns_per_tick, 0.50),
                percentile(&prepared.batch_ns_per_tick, 0.50),
                owned.digest,
                owned.events
            );
        }
    }
    std::fs::write(output_path, csv)?;
    println!("wrote {output_path}");
    Ok(())
}

/**
 * Reject invalid tick or channel counts before allocating benchmark fixtures.
 */
fn validate_arguments(ticks: usize, channel_counts: &[usize]) -> ExampleResult<()> {
    if ticks == 0 || channel_counts.is_empty() || channel_counts.contains(&0) {
        return Err("ticks and channel counts must be positive".into());
    }
    if ticks
        .checked_mul(*channel_counts.iter().max().unwrap())
        .is_none()
    {
        return Err("aggregate tick count overflowed".into());
    }
    Ok(())
}

/**
 * Convert a tick count to the exact logical duration with checked arithmetic.
 */
fn duration_for_ticks(ticks: usize) -> ExampleResult<Duration> {
    let ticks = u32::try_from(ticks).map_err(|_| "tick count exceeds duration range")?;
    CYCLE
        .checked_mul(ticks)
        .ok_or_else(|| "required logical duration overflowed".into())
}

/**
 * Prepare matched channels, preflight their sequence, warm them, and measure ticks.
 */
fn measure(
    law: Law,
    interface: Interface,
    channel_count: usize,
    required_duration: Duration,
    ticks_per_channel: usize,
) -> ExampleResult<Summary> {
    let mut channels = Vec::with_capacity(channel_count);
    for channel_index in 0..channel_count {
        channels.push(prepare_channel(law, interface, channel_index)?);
    }
    for channel in &channels {
        preflight_duration(channel, required_duration)?;
    }
    for _ in 0..WARMUP_TICKS {
        for channel in &mut channels {
            advance(channel, interface, None)?;
        }
    }

    let batch_count = ticks_per_channel.div_ceil(BATCH_SIZE);
    let mut batch_ns_per_tick = Vec::with_capacity(batch_count);
    let mut observation = Observation::new();
    let measurement_started = Instant::now();
    for batch_index in 0..batch_count {
        let first_tick = batch_index * BATCH_SIZE;
        let ticks_in_batch = BATCH_SIZE.min(ticks_per_channel - first_tick);
        let batch_started = Instant::now();
        for _ in 0..ticks_in_batch {
            for channel in &mut channels {
                advance(channel, interface, Some(&mut observation))?;
            }
        }
        batch_ns_per_tick.push(
            batch_started.elapsed().as_nanos() as f64 / (ticks_in_batch * channel_count) as f64,
        );
    }
    let elapsed = measurement_started.elapsed();
    batch_ns_per_tick.sort_by(f64::total_cmp);
    if observation.starts == 0 || observation.completions == 0 || observation.velocity_samples == 0
    {
        return Err(format!(
            "{} workload did not cross a movement boundary during measurement",
            law.label()
        )
        .into());
    }
    Ok(Summary {
        digest: observation.digest,
        events: observation.events,
        starts: observation.starts,
        completions: observation.completions,
        velocity_samples: observation.velocity_samples,
        batch_ns_per_tick,
        elapsed,
    })
}

/**
 * Construct one executor and its owned movement queue for the selected interface.
 */
fn prepare_channel(law: Law, interface: Interface, channel_index: usize) -> ExampleResult<Channel> {
    let axes = axis_space()?;
    let movements = movements(law, &axes, channel_index)?;
    let queued_duration = movements
        .iter()
        .map(TimedMovement::duration)
        .sum::<Duration>();
    let initial_position = movements
        .first()
        .ok_or("movement queue is empty")?
        .start()
        .clone();
    let mut position_limits = AxisLimits::builder(axes.clone());
    for axis in axes.axes() {
        position_limits = position_limits.axis(
            axis.name(),
            AxisLimit::new(Some(-10_000.0), Some(10_000.0))?,
        );
    }
    let validator = PositionLimitValidator::new(position_limits.build()?);
    let mut executor = MotionExecutor::builder()
        .initial_position(initial_position)
        .validator(validator)
        .build()?;
    let movement_count = movements.len();
    let identifiers =
        executor.enqueue_group(movements.into_iter().map(TimedMovementPrimitive::new))?;
    if identifiers.len() != movement_count {
        return Err("executor queue did not retain every planned movement".into());
    }
    if let Interface::Prepared = interface {
        executor.prepare(ExecutionCapacities {
            events: 2 * movement_count + 1,
            proposals: 1,
            retirements: movement_count,
            transitions: movement_count,
            velocity: true,
        })?;
    }
    executor.start()?;
    Ok(Channel {
        executor,
        queued_duration,
    })
}

/**
 * Declare twelve linear axes in a stable order for every channel fixture.
 */
fn axis_space() -> ExampleResult<AxisSpace> {
    let mut builder = AxisSpace::builder();
    for index in 0..AXIS_COUNT {
        builder = builder.linear(format!("A{index}"));
    }
    Ok(builder.build()?)
}

/**
 * Precompute a long connected sequence using the selected temporal law.
 */
fn movements(
    law: Law,
    axes: &AxisSpace,
    channel_index: usize,
) -> ExampleResult<Vec<TimedMovement>> {
    let phase = channel_index as f64 * 0.13;
    let point = |index: usize| -> ExampleResult<Position> {
        let step = index as f64;
        let coordinates: Vec<_> = (0..AXIS_COUNT)
            .map(|axis| {
                step * (4.0 + axis as f64 * 0.04)
                    + (step * (0.13 + axis as f64 * 0.003) + phase + axis as f64).sin()
                        * (1.0 + axis as f64 * 0.05)
            })
            .collect();
        Ok(axes.position(coordinates)?)
    };
    let mut kinematic_builder = AxisKinematicLimits::builder(axes.clone());
    for axis in axes.axes() {
        let mut limit = AxisKinematicLimit::default()
            .with_velocity(100.0)?
            .with_acceleration(200.0)?
            .with_deceleration(200.0)?;
        if law == Law::SCurve {
            limit = limit.with_jerk(1000.0)?;
        }
        kinematic_builder = kinematic_builder.axis(axis.name(), limit);
    }
    let kinematic_limits = kinematic_builder.build()?;
    let mut result = Vec::with_capacity(MOVEMENT_COUNT);
    for index in 0..MOVEMENT_COUNT {
        let start = point(index)?;
        let target = point(index + 1)?;
        result.push(match law {
            Law::Uniform => MotionPlanner::new().plan_linear(start, target, UNIFORM_DURATION)?,
            Law::Trapezoidal => MotionPlanner::new().plan_linear_constrained(
                start,
                target,
                FeedRate::millimeters_per_second(80.0)?,
                &kinematic_limits,
                &TrapezoidalProfileGenerator,
            )?,
            Law::SCurve => MotionPlanner::new().plan_linear_constrained(
                start,
                target,
                FeedRate::millimeters_per_second(80.0)?,
                &kinematic_limits,
                &SCurveMotionLaw,
            )?,
        });
    }
    Ok(result)
}

/**
 * Confirm a channel's queued motion covers warm-up and all measured logical time.
 */
fn preflight_duration(channel: &Channel, required_duration: Duration) -> ExampleResult<()> {
    if channel.queued_duration < required_duration {
        return Err(format!(
            "preflight failed: queue lasts {:?}, requires {required_duration:?}",
            channel.queued_duration
        )
        .into());
    }
    Ok(())
}

/**
 * Advance one interface and validate its complete public tick observation.
 */
fn advance(
    channel: &mut Channel,
    interface: Interface,
    observation: Option<&mut Observation>,
) -> ExampleResult<()> {
    match interface {
        Interface::Owned => {
            let step = channel.executor.tick(CYCLE)?;
            let snapshot = step.snapshot();
            if snapshot.state() != ExecutionState::Running
                || step.consumed_time() != CYCLE
                || !step.remaining_time().is_zero()
            {
                return Err("owned tick violated running-state or time accounting".into());
            }
            if let Some(observation) = observation {
                observation.record_owned(&step)?;
            }
        }
        Interface::Prepared => {
            let step = channel.executor.tick_prepared(CYCLE)?;
            if step.outcome() != PreparedOutcome::Complete
                || step.state() != ExecutionState::Running
                || step.consumed_time() != CYCLE
                || !step.remaining_time().is_zero()
            {
                return Err("prepared tick violated outcome, state or time accounting".into());
            }
            if let Some(observation) = observation {
                observation.record_prepared(&step)?;
            }
        }
    }
    Ok(())
}

struct Observation {
    digest: u64,
    events: usize,
    starts: usize,
    completions: usize,
    velocity_samples: usize,
}

impl Observation {
    /**
     * Initialize a deterministic rolling digest for the measured observations.
     */
    fn new() -> Self {
        Self {
            digest: 0xcbf2_9ce4_8422_2325,
            events: 0,
            starts: 0,
            completions: 0,
            velocity_samples: 0,
        }
    }

    /**
     * Record owned positions, velocity, state, time, identity, and lifecycle events.
     */
    fn record_owned(&mut self, step: &ExecutionStep) -> ExampleResult<()> {
        let snapshot = step.snapshot();
        self.record_state(
            snapshot.commanded_position(),
            snapshot.commanded_velocity(),
            snapshot.state(),
            snapshot.execution_time(),
            snapshot.active_primitive().map(PrimitiveId::value),
        )?;
        for event in step.events() {
            match event {
                ExecutionEvent::PrimitiveStarted {
                    primitive_id,
                    name,
                    execution_time,
                } => {
                    if name != "timed movement" {
                        return Err("unexpected owned primitive-start event name".into());
                    }
                    self.record_event(1, Some(primitive_id.value()), *execution_time, None);
                    self.starts += 1;
                }
                ExecutionEvent::PrimitiveCompleted {
                    primitive_id,
                    execution_time,
                    position,
                } => {
                    self.record_event(
                        2,
                        Some(primitive_id.value()),
                        *execution_time,
                        Some(position),
                    );
                    self.completions += 1;
                }
                ExecutionEvent::PrimitiveFaulted { .. } => {
                    return Err("owned channel emitted a primitive fault".into());
                }
                ExecutionEvent::ExecutionCompleted { .. } => {
                    return Err("owned channel completed before measurement ended".into());
                }
            }
        }
        Ok(())
    }

    /**
     * Record prepared positions, velocity, state, time, identity, and lifecycle events.
     */
    fn record_prepared(&mut self, step: &PreparedStep<'_>) -> ExampleResult<()> {
        self.record_state(
            step.commanded_position(),
            step.commanded_velocity(),
            step.state(),
            step.execution_time(),
            step.active_primitive().map(PrimitiveId::value),
        )?;
        for (index, event) in step.events().iter().enumerate() {
            match event {
                PreparedEvent::PrimitiveStarted {
                    primitive_id,
                    execution_time,
                } => {
                    self.record_event(1, Some(primitive_id.value()), *execution_time, None);
                    self.starts += 1;
                }
                PreparedEvent::PrimitiveCompleted {
                    primitive_id,
                    execution_time,
                } => {
                    let position = step
                        .completion_position(index)
                        .ok_or("prepared completion event lacks its command position")?;
                    self.record_event(
                        2,
                        Some(primitive_id.value()),
                        *execution_time,
                        Some(position),
                    );
                    self.completions += 1;
                }
                PreparedEvent::PrimitiveFaulted { .. } => {
                    return Err("prepared channel emitted a primitive fault".into());
                }
                PreparedEvent::ExecutionCompleted { .. } => {
                    return Err("prepared channel completed before measurement ended".into());
                }
            }
        }
        Ok(())
    }

    /**
     * Add the current full-dimensional command and active diagnostics to the digest.
     */
    fn record_state(
        &mut self,
        position: &Position,
        velocity: Option<&CommandedVelocity>,
        state: ExecutionState,
        execution_time: Duration,
        active_id: Option<u64>,
    ) -> ExampleResult<()> {
        if position.as_slice().len() != AXIS_COUNT
            || position.as_slice().iter().any(|value| !value.is_finite())
            || state != ExecutionState::Running
        {
            return Err("tick produced an invalid state or commanded position".into());
        }
        self.mix(u64::from(state == ExecutionState::Running));
        self.mix(execution_time.as_nanos() as u64);
        self.mix(active_id.unwrap_or(0));
        for coordinate in position.as_slice() {
            self.mix(coordinate.to_bits());
        }
        self.mix(u64::from(velocity.is_some()));
        if let Some(velocity) = velocity {
            if velocity.axis_velocities().len() != AXIS_COUNT {
                return Err("physical velocity has the wrong axis count".into());
            }
            for component in velocity.axis_velocities() {
                let component = component.ok_or("physical velocity omitted an axis component")?;
                if !component.is_finite() {
                    return Err("velocity observation is not finite".into());
                }
                self.mix(component.to_bits());
            }
            let path_velocity = velocity
                .path_velocity()
                .ok_or("physical velocity omitted the path component")?;
            if !path_velocity.value().is_finite() {
                return Err("path velocity observation is not finite".into());
            }
            self.mix(path_velocity.value().to_bits());
            self.velocity_samples += 1;
        } else {
            for _ in 0..AXIS_COUNT {
                self.mix(0);
            }
            self.mix(0);
        }
        Ok(())
    }

    /**
     * Add the lifecycle kind, identity, logical timestamp, and completion point.
     */
    fn record_event(
        &mut self,
        kind: u64,
        primitive_id: Option<u64>,
        execution_time: Duration,
        position: Option<&Position>,
    ) {
        self.mix(kind);
        self.mix(primitive_id.unwrap_or(0));
        self.mix(execution_time.as_nanos() as u64);
        if let Some(position) = position {
            for coordinate in position.as_slice() {
                self.mix(coordinate.to_bits());
            }
        }
        self.events += 1;
    }

    /**
     * Update the FNV-1a digest with one exact observation value.
     */
    fn mix(&mut self, value: u64) {
        self.digest ^= value;
        self.digest = self.digest.wrapping_mul(0x0000_0100_0000_01b3);
    }
}

/**
 * Append one sorted-latency result row in CSV form.
 */
fn append_row(
    csv: &mut String,
    law: Law,
    interface: Interface,
    channels: usize,
    ticks_per_channel: usize,
    summary: &Summary,
) {
    let total_ticks = channels * ticks_per_channel;
    let ticks_per_second = total_ticks as f64 / summary.elapsed.as_secs_f64();
    csv.push_str(&format!(
        "{},{},{AXIS_COUNT},{channels},{ticks_per_channel},{total_ticks},{},{:.2},{:.2},{:.2},{:.2},{ticks_per_second:.2},{:.3},{:.6},{:016x},{},{},{},{}\n",
        law.label(),
        interface.label(),
        CYCLE.as_nanos(),
        percentile(&summary.batch_ns_per_tick, 0.50),
        percentile(&summary.batch_ns_per_tick, 0.95),
        percentile(&summary.batch_ns_per_tick, 0.99),
        summary.batch_ns_per_tick.last().copied().unwrap_or_default(),
        ticks_per_channel as f64 * CYCLE.as_secs_f64(),
        summary.elapsed.as_secs_f64(),
        summary.digest,
        summary.events,
        summary.starts,
        summary.completions,
        summary.velocity_samples,
    ));
}

/**
 * Select the nearest-rank percentile from sorted batch latency observations.
 */
fn percentile(sorted: &[f64], percentile: f64) -> f64 {
    sorted[((percentile * sorted.len() as f64).ceil() as usize)
        .saturating_sub(1)
        .min(sorted.len() - 1)]
}
