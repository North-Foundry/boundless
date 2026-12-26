use boundless_sdk::{MotionError, TimedMovement};
use std::time::Duration;

/**
 * Print movement-local coordinates and available analytical velocities at each period and endpoint.
 */
pub fn print_samples(movements: &[TimedMovement], period: Duration) -> Result<(), MotionError> {
    assert!(!period.is_zero());
    for movement in movements {
        let mut elapsed = Duration::ZERO;
        loop {
            let sample = movement.sample_at(elapsed)?;
            println!(
                "{elapsed:?} {:?} {:?}",
                sample.position().as_slice(),
                sample.commanded_velocity()
            );
            if elapsed == movement.duration() {
                break;
            }
            elapsed = (elapsed + period).min(movement.duration());
        }
    }
    Ok(())
}
