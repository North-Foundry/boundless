use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::EuclideanMetric;

/// An external behavior traversing a piecewise-linear four-axis contour in both directions.
pub struct AdaptiveContourMovement {
    cursor: TrajectoryCursor,
    started_at: Duration,
}

impl AdaptiveContourMovement {
    /**
     * Build a continuous contour measured by the Euclidean metric in four millimeter coordinates.
     */
    pub fn new(axes: &AxisSpace, starting_x: f64) -> Result<Self, Box<dyn std::error::Error>> {
        let coordinates = [
            [starting_x, 0.0, 0.0, 0.0],
            [starting_x + 2.0, 0.0, 0.0, 0.0],
            [starting_x + 2.0, 2.0, 0.0, 0.0],
            [starting_x + 2.0, 2.0, 2.0, 0.0],
            [starting_x + 2.0, 2.0, 2.0, 2.0],
        ];
        let mut builder = Trajectory::builder(EuclideanMetric);
        for pair in coordinates.windows(2) {
            builder.push(LinearPath::new(
                axes.position(pair[0])?,
                axes.position(pair[1])?,
            )?)?;
        }
        Ok(Self {
            cursor: TrajectoryCursor::new(builder.build()?),
            started_at: Duration::ZERO,
        })
    }

    /**
     * Sample the contour control policy at the beginning of each call.
     */
    fn velocity(&self, execution_time: Duration) -> f64 {
        match (execution_time - self.started_at).as_secs() {
            0 => 6.0,
            1 => -5.0,
            2 => 0.0,
            _ => 4.0,
        }
    }
}

impl MotionPrimitive for AdaptiveContourMovement {
    /**
     * Return a descriptive name for all directions and segments of this primitive.
     */
    fn name(&self) -> &str {
        "adaptive contour"
    }

    /**
     * Check the contour start and record the primitive's logical activation time.
     */
    fn initialize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        if self.cursor.position()? != *context.commanded_position() {
            return Err(PrimitiveError::new(
                "example.contour.start",
                "contour start must match the committed position",
            ));
        }
        self.started_at = context.execution_time();
        Ok(())
    }

    /**
     * Submit all traversed corners with the final position for mandatory validation.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        let step = self.cursor.advance(
            self.velocity(context.execution_time()),
            &AxisUnit::Millimeters,
            time,
        )?;
        let consumed_time = step.consumed_time();
        let waypoints = step.into_waypoints();
        if !waypoints.is_empty() {
            context.command_positions(waypoints)?;
        }
        context
            .report_diagnostics(MotionDiagnostics::new().with_progress(self.cursor.progress()))?;
        Ok(if self.cursor.is_at_end() {
            PrimitiveResult::completed(consumed_time)
        } else {
            PrimitiveResult::running(time)
        })
    }
}

/**
 * Demonstrate a multisegment reversal, a hold, and completion with one active identity.
 */
#[cfg(not(test))]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("U")
        .linear("V")
        .build()?;
    let mut executor = MotionExecutor::new(axes.position([0.0, 0.0, 0.0, 0.0])?)?;
    let contour = executor.enqueue(AdaptiveContourMovement::new(&axes, 0.0)?)?;
    executor.start()?;
    for expected in [
        [2.0, 2.0, 2.0, 0.0],
        [1.0, 0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0, 0.0],
        [2.0, 2.0, 1.0, 0.0],
        [2.0, 2.0, 2.0, 2.0],
    ] {
        let step = executor.tick(Duration::from_secs(1))?;
        let snapshot = step.snapshot();
        assert_eq!(snapshot.commanded_position().as_slice(), &expected);
        if snapshot.state() == ExecutionState::Running {
            assert_eq!(snapshot.active_primitive(), Some(contour));
            assert_eq!(snapshot.pending_count(), 0);
        }
        println!(
            "t={} ms, position={expected:?}",
            snapshot.execution_time().as_millis()
        );
    }
    assert_eq!(executor.state(), ExecutionState::Completed);
    assert_eq!(
        executor.snapshot().execution_time(),
        Duration::from_millis(4750)
    );
    Ok(())
}
