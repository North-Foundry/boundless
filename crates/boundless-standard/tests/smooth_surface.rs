use boundless_sdk::prelude::*;
use boundless_standard::CircularBlendingStrategy;

/**
 * Near the central zero crossing, Z carries the direction of a short arm
 * whose dominant X coordinate has already undergone two translated trims.
 */
#[test]
fn smooth_surface_trims() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()?;
    let point = |index: usize| {
        let t = index as Scalar / 96.0;
        axes.position([
            70.0 * t,
            12.0 * (t * 5.0 * std::f64::consts::PI).sin(),
            2.5 * (t * 3.0 * std::f64::consts::PI).cos(),
        ])
    };
    let mut blocks = Vec::new();
    for index in 0..96 {
        blocks.push(
            MotionBlock::new(
                LinearPath::new(point(index)?, point(index + 1)?)?,
                FeedRate::millimeters_per_second(45.0)?,
            )
            .with_path_control(PathControl::Blend {
                tolerance: PathTolerance::new(0.02)?,
            }),
        );
    }
    let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    assert_eq!(geometry.segments().len(), 191);
    Ok(())
}
