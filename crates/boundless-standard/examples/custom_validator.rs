use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::LinearMovement;

/// Rejects a final commanded position inside an application-defined interval.
struct ForbiddenTarget {
    low: f64,
    high: f64,
}

impl MotionValidator for ForbiddenTarget {
    /**
     * Check the final commanded X coordinate against the forbidden interval.
     */
    fn validate(
        &self,
        context: &ValidationContext<'_>,
        motion: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        let target = motion.target_position().as_slice()[0];
        if (self.low..=self.high).contains(&target) {
            return Err(ValidationError::new(MotionFault::new(
                "example.motion.forbidden_target",
                "example.validator",
                format!("commanded slide position {target} is inside the forbidden interval"),
                context.primitive_id(),
                context.execution_time(),
                FaultDetails::new()
                    .with_metadata("axis", "slide")
                    .with_metadata("requested", target.to_string()),
            )));
        }
        Ok(())
    }
}

/**
 * Register the external validator and verify that its rejection preserves committed motion.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("slide").build()?;
    let mut executor = MotionExecutor::builder()
        .initial_position(axes.position([0.0])?)
        .validator(ForbiddenTarget {
            low: 2.0,
            high: 4.0,
        })
        .build()?;
    for target in [1.0, 3.0] {
        executor.enqueue(
            LinearMovement::builder()
                .target(AxisTarget::new("slide", target))
                .timing(Duration::from_secs(1))
                .build()?,
        )?;
    }
    executor.start()?;
    executor.tick(Duration::from_secs(1))?;
    let rejection = executor
        .tick(Duration::from_secs(1))
        .expect_err("target is forbidden");
    let fault = rejection.fault().expect("structured validator fault");
    assert_eq!(fault.code.as_str(), "example.motion.forbidden_target");
    assert_eq!(fault.source.as_str(), "example.validator");
    assert_eq!(fault.details.metadata()["requested"], "3");
    assert_eq!(
        executor
            .snapshot()
            .commanded_position()
            .coordinate("slide")?,
        1.0
    );
    println!(
        "{} rejected slide=3 mm and preserved slide=1 mm",
        fault.code
    );
    Ok(())
}
