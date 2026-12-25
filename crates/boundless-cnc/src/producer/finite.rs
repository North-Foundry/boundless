//! Prepare a complete bounded path before admitting a mixed operation.

use super::{Positions, Stream};
use crate::{
    Axis, AxisOwnership, Error, Limits,
    cycle::Sample,
    ramp::{Ramp, ramp_width},
};
use boundless_runtime::Runtime;
use crossbeam_channel::bounded;
use std::sync::Arc;

// Each sample occupies MAX_AXES f64s. Bound memory and generation time even
// for programs containing very long moves or very small cycle periods.
const MAX_SAMPLES: usize = 262_144;

impl Stream {
    /**
     * Compile and plan a complete machine path outside the cyclic worker.
     * On success, advance the preparation reference to the stationary endpoint.
     * No reference changes are made if compilation or planning fails.
     */
    pub(crate) fn planned(
        source: String,
        axes: &[Axis],
        limits: Limits,
        sample: &mut Sample,
        runtime: &Runtime,
    ) -> Result<Stream, Error> {
        let ownership = AxisOwnership::all(axes.len()).map_err(|_| Error::Configuration)?;
        if !runtime
            .axis_names()
            .iter()
            .map(String::as_str)
            .eq(axes.iter().map(|axis| axis.id.as_str()))
        {
            return Err(Error::Configuration);
        }
        let program = Arc::new(runtime.compile(&source).map_err(|_| Error::Configuration)?);
        let width = ramp_width(limits)?;
        let initial: Vec<_> = sample.command[..axes.len()]
            .iter()
            .map(|c| c.position)
            .collect();
        if initial.iter().any(|position| !position.is_finite())
            || sample.command[..axes.len()]
                .iter()
                .any(|c| c.velocity != 0.)
        {
            return Err(Error::Configuration);
        }
        let limits = super::planning_limits(limits);
        let mut points = Vec::<Positions>::new();
        let mut failed = false;
        let mut moved = false;
        let result = boundless_runtime::run(program, &initial, limits, |positions| {
            if positions.len() != axes.len()
                || positions.iter().any(|p| !p.is_finite())
                || points.len() == MAX_SAMPLES
                || points.try_reserve(1).is_err()
            {
                failed = true;
                return false;
            }
            moved |= positions != initial.as_slice();
            let mut point = [0.; crate::machine::MAX_AXES];
            point[..positions.len()].copy_from_slice(positions);
            points.push(point);
            true
        });
        if result.is_err() || failed || !moved {
            return Err(Error::Configuration);
        }
        let final_point = *points.last().ok_or(Error::Empty)?;
        let (sender, receiver) = bounded(points.len());
        let (done, terminal) = bounded(1);
        for point in points {
            // The channel is sized for the complete path and has no other writer.
            sender.try_send(point).map_err(|_| Error::Fault)?;
        }
        done.try_send(Ok(())).map_err(|_| Error::Fault)?;
        for (axis, &position) in final_point[..axes.len()].iter().enumerate() {
            sample.command[axis].position = position;
            sample.command[axis].velocity = 0.;
            sample.feedback[axis].position = position;
            sample.feedback[axis].velocity = 0.;
        }
        Ok(Stream {
            ownership,
            points: receiver,
            terminal,
            ramp: Ramp::new(width),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    /**
     * Use the ordinary one millisecond machine period.
     */
    fn limits() -> Limits {
        Limits {
            velocity: 10.,
            acceleration: 100.,
            jerk: 1000.,
            cycle: Duration::from_millis(1),
        }
    }

    /**
     * Initialize planning from the command rather than a feedback offset.
     */
    #[test]
    fn prepares_from_command_and_publishes_stationary_endpoint() {
        let axes = [Axis {
            id: "X".into(),
            initial: 0.,
        }];
        let mut sample = Sample::default();
        sample.command[0].position = 3.;
        sample.feedback[0].position = 2.;
        let runtime = Runtime::new(&["X".into()], boundless_standard::dialects::standard).unwrap();
        let stream = Stream::planned(
            "G90 G01 X4 F600".into(),
            &axes,
            limits(),
            &mut sample,
            &runtime,
        )
        .unwrap();
        assert_eq!(stream.terminal.try_recv(), Ok(Ok(())));
        let last = stream.points.try_iter().last().unwrap();
        assert_eq!(last[0], 4.);
        assert_eq!(sample.command[0].position, 4.);
        assert_eq!(sample.feedback[0].position, 4.);
        assert_eq!(sample.command[0].velocity, 0.);
        assert_eq!(sample.feedback[0].velocity, 0.);
    }

    /**
     * Require an actual planned displacement.
     */
    #[test]
    fn rejects_modal_only_without_changing_reference() {
        let axes = [Axis {
            id: "X".into(),
            initial: 0.,
        }];
        let mut sample = Sample::default();
        sample.command[0].position = 3.;
        sample.feedback[0].position = 3.;
        let runtime = Runtime::new(&["X".into()], boundless_standard::dialects::standard).unwrap();
        assert!(Stream::planned("G90".into(), &axes, limits(), &mut sample, &runtime).is_err());
        assert_eq!(sample.command[0].position, 3.);
        assert_eq!(sample.feedback[0].position, 3.);
    }
}
