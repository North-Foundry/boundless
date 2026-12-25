use std::time::Duration;

use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, ReactiveLinearPath,
};

/**
 * An external strategy can construct independent lines to points on a square
 * using only the public SDK.
 */
#[test]
fn square_destinations_use_public_geometry() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let origin = axes.position([3.0, -2.0, 7.0]).unwrap();
    let offsets = [
        [2.0, 0.0],
        [2.0, 2.0],
        [0.0, 2.0],
        [-2.0, 2.0],
        [-2.0, 0.0],
        [-2.0, -2.0],
        [0.0, -2.0],
        [2.0, -2.0],
    ];
    let limit = AxisKinematicLimit::new(Some(2.0), Some(4.0), Some(4.0), Some(20.0)).unwrap();
    let limits = AxisKinematicLimits::new(axes.clone(), [limit; 3]).unwrap();
    for [dx, dy] in offsets {
        let target = axes.position([3.0 + dx, -2.0 + dy, 7.0]).unwrap();
        let path = LinearPath::new(origin.clone(), target).unwrap();
        let (start, end) = path.endpoints();
        assert_eq!(start.as_slice(), origin.as_slice());
        assert_eq!(end.as_slice(), &[3.0 + dx, -2.0 + dy, 7.0]);
        let length = path.euclidean_length().unwrap().value();
        assert!((length - dx.hypot(dy)).abs() < 1e-12);
        let mut motion = ReactiveLinearPath::new(path, &limits).unwrap();
        let state = motion.tick(1.0, Duration::from_millis(1)).unwrap();
        assert!(state.position > 0.0);
    }
}
