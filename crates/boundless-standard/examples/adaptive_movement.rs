use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::EuclideanMetric;
#[cfg(not(test))]
use boundless_standard::PositionLimitValidator;

/// A technology-neutral, cycle-driven movement along an affine path.
pub struct AdaptiveMovement {
    cursor: PathCursor<'static>,
    started_at: Duration,
    forward_velocity: f64,
    backward_velocity: f64,
}

impl AdaptiveMovement {
    /**
     * Construct an adaptive movement with positive forward and reverse speed magnitudes.
     */
    pub fn new(start: Position, target: Position) -> Result<Self, Box<dyn std::error::Error>> {
        Ok(Self {
            cursor: PathCursor::new(LinearPath::new(start, target)?, EuclideanMetric)?,
            started_at: Duration::ZERO,
            forward_velocity: 4.0,
            backward_velocity: 2.0,
        })
    }

    /**
     * Sample a deterministic application policy at the start of the caller's cycle.
     */
    fn factor(&self, execution_time: Duration) -> f64 {
        match (execution_time - self.started_at).as_secs() {
            1 => 0.0,
            2 => -1.0,
            _ => 1.0,
        }
    }
}

impl MotionPrimitive for AdaptiveMovement {
    /**
     * Name this SDK consumer's externally implemented primitive.
     */
    fn name(&self) -> &str {
        "adaptive movement"
    }

    /**
     * Check the geometric start against the committed position and establish local time.
     */
    fn initialize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        if self.cursor.position()? != *context.commanded_position() {
            return Err(PrimitiveError::new(
                "example.adaptive.start",
                "adaptive path start must match the committed position",
            ));
        }
        self.started_at = context.execution_time();
        Ok(())
    }

    /**
     * Apply the current signed factor and let the cursor report exact time at the forward boundary.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        let factor = self.factor(context.execution_time());
        if !(-1.0..=1.0).contains(&factor) {
            return Err(PrimitiveError::new(
                "example.adaptive.invalid_factor",
                "advancement factor is outside [-1, 1]",
            ));
        }
        let velocity = factor
            * if factor < 0.0 {
                self.backward_velocity
            } else {
                self.forward_velocity
            };
        let step = self
            .cursor
            .advance(velocity, &AxisUnit::Millimeters, time)?;
        context.command_position_with_diagnostics(
            step.position().clone(),
            MotionDiagnostics::new().with_progress(self.cursor.progress()),
        )?;
        Ok(if self.cursor.is_at_end() {
            PrimitiveResult::completed(step.consumed_time())
        } else {
            PrimitiveResult::running(time)
        })
    }
}

/**
 * Drive the example with one-second cycles and mandatory position validation.
 */
#[cfg(not(test))]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("slide").build()?;
    let limits = AxisLimits::builder(axes.clone())
        .axis("slide", AxisLimit::new(Some(0.0), Some(8.0))?)
        .build()?;
    let mut executor = MotionExecutor::builder()
        .initial_position(axes.position([0.0])?)
        .validator(PositionLimitValidator::new(limits))
        .build()?;
    executor.enqueue(AdaptiveMovement::new(
        axes.position([0.0])?,
        axes.position([8.0])?,
    )?)?;
    executor.start()?;
    for expected in [4.0, 4.0, 2.0, 6.0, 8.0] {
        let step = executor.tick(Duration::from_secs(1))?;
        let coordinate = step.snapshot().commanded_position().coordinate("slide")?;
        assert_eq!(coordinate, expected);
        println!(
            "t={} ms, slide={coordinate} mm",
            step.snapshot().execution_time().as_millis()
        );
    }
    assert_eq!(executor.state(), ExecutionState::Completed);
    assert_eq!(
        executor.snapshot().execution_time(),
        Duration::from_millis(4500)
    );
    Ok(())
}
