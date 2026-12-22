//! Deterministic bounded runs through the generic cyclic worker.

use super::*;
use crate::ramp::ramp_width;

const MOVING_UPDATES: usize = 1_000_000;
const CHUNK: usize = 12_288;
const POINTS: usize = 16_384;

struct Random(u64);

impl Random {
    /**
     * Advance a fixed-seed xorshift sequence.
     */
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    /**
     * Sample an inclusive logical tick range.
     */
    fn between(&mut self, low: usize, high: usize) -> usize {
        low + (self.next() % (high - low + 1) as u64) as usize
    }
}

/**
 * Prefill a quintic path with zero endpoint velocity and acceleration.
 * The small displacement keeps sampled derivatives well inside axis limits.
 */
fn smooth_stream(starve: bool) -> (Stream, Sender<Result<(), &'static str>>) {
    let count = if starve { 1_200 } else { POINTS };
    let ownership = AxisOwnership::new(3, &[0]).unwrap();
    let (sender, points) = bounded(count);
    let (done, terminal) = bounded(1);
    for step in 1..=count {
        let t = step as f64 / POINTS as f64;
        let progress = t.powi(3) * (10. + t * (-15. + 6. * t));
        let mut point = [0.; MAX_AXES];
        point[0] = INITIAL[0] + 2. * progress;
        sender.send(point).unwrap();
    }
    (
        Stream {
            ownership,
            points,
            terminal,
            ramp: Ramp::new(ramp_width(limits()).unwrap()),
        },
        done,
    )
}

/**
 * Count only exchanges that actually command motion. Fixed size runs avoid
 * subtracting a braking reserve from a potentially tiny final remainder.
 */
#[test]
#[ignore = "run in release mode for the million active preparation stress check"]
fn million_tick_composite_worker() {
    let mut random = Random(0x71d4_5a9b_28c3_06ef);
    let mut simultaneous = 0;
    let mut moving = 0;
    let mut exchanges = 0;
    let mut runs = 0;
    let mut faults = [0; 2];
    let mut reversals = 0;
    let mut pauses = 0;
    while simultaneous < MOVING_UPDATES {
        assert!(runs < 300, "insufficient simultaneous motion");
        let scenario = runs % 8;
        let seed = random.next();
        let direction = if seed & 1 == 0 { 1. } else { -1. };
        let pause = random.between(2_900, 3_000);
        let resume = random.between(5_350, 5_450);
        let stop = random.between(9_700, 9_800);
        let turns = [
            random.between(850, 1_000),
            random.between(1_900, 2_100),
            random.between(6_150, 6_300),
            random.between(7_250, 7_450),
            random.between(8_450, 8_650),
        ];
        let fault_tick = random.between(1_100, 1_300);
        let delayed = random.between(0, 1);
        let (stream, done) = smooth_stream(scenario == 1);
        if scenario != 1 {
            done.try_send(Ok(())).unwrap();
        }
        let composite = pair(limits(), stream.ownership);
        let mut start = Some(stream);
        let mut rng = Random(seed);
        let result = run_execution(
            limits(),
            CHUNK,
            |_| composite,
            move |tick, commands, feedback| {
                if tick > 1 {
                    feedback[2].velocity = 0.1;
                }
                if (pause + 30..pause + 2100).contains(&tick) && commands[delayed].velocity == 0. {
                    feedback[delayed].velocity = 0.1;
                }
                let action = if tick == 1 {
                    Some(Action::Start((start.take(), Some(direction * 1.5))))
                } else if scenario == 1 {
                    None
                } else if scenario == 2 && tick == fault_tick {
                    Some(Action::Start((None, Some(f64::NAN))))
                } else if scenario == 2 && tick > fault_tick {
                    None
                } else if tick == pause {
                    Some(Action::Pause)
                } else if tick == resume {
                    Some(Action::Resume)
                } else if tick == stop {
                    Some(Action::Stop)
                } else if tick < stop && !(pause..=resume).contains(&tick) {
                    let sign = if turns.iter().filter(|&&turn| tick >= turn).count() % 2 == 0 {
                        direction
                    } else {
                        -direction
                    };
                    let magnitude = 0.75 + (rng.next() % 751) as f64 / 1_000.;
                    Some(Action::Start((None, Some(sign * magnitude))))
                } else {
                    None
                };
                // Keep the terminal sender alive through starvation and teardown.
                let _ = &done;
                Ok(action)
            },
        );

        let dt = limits().cycle.as_secs_f64();
        let mut previous = [Setpoint::default(); 2];
        for axis in 0..2 {
            previous[axis].position = INITIAL[axis];
        }
        let mut acceleration = [0_f64; 2];
        let mut last_sign = 0;
        let mut turns_observed = 0;
        for (index, commands) in result.commands.iter().enumerate() {
            // Exchange index n carries the command prepared after action n.
            if !matches!(scenario, 1 | 2)
                && index > 0
                && index < stop
                && !(pause..=resume).contains(&index)
                && commands[0].velocity > 0.
                && commands[1].velocity != 0.
            {
                simultaneous += 1;
            }
            assert_eq!(
                commands[2],
                Setpoint {
                    position: INITIAL[2],
                    velocity: 0.
                }
            );
            if commands[0].velocity != 0. || commands[1].velocity != 0. {
                moving += 1;
            }
            for axis in 0..2 {
                let command = commands[axis];
                assert!(command.position.is_finite() && command.velocity.is_finite());
                assert!(command.velocity.abs() <= limits().velocity + 1e-8);
                let next_acceleration = (command.velocity - previous[axis].velocity) / dt;
                let jerk = (next_acceleration - acceleration[axis]) / dt;
                // Planned velocity is a backward position difference. Allow
                // binary64 position rounding in its second difference.
                let (a_slack, j_slack) = if axis == 0 {
                    (1e-7, 1e-3)
                } else {
                    (1e-8, 1e-6)
                };
                assert!(
                    next_acceleration.abs() <= limits().acceleration + a_slack,
                    "run {runs} axis {axis} acceleration {next_acceleration}"
                );
                assert!(
                    jerk.abs() <= limits().jerk + j_slack,
                    "run {runs} axis {axis} jerk {jerk}"
                );
                if axis == 0 {
                    assert!(command.velocity >= -1e-10);
                    assert!(
                        (command.position - previous[axis].position - command.velocity * dt).abs()
                            <= 1e-12
                    );
                } else {
                    let integral = (command.velocity + previous[axis].velocity) * dt / 2.;
                    assert!(
                        (command.position - previous[axis].position - integral).abs()
                            <= limits().jerk * dt.powi(3) / 12. + 1e-12
                    );
                    let sign = if command.velocity > 0.05 {
                        1
                    } else if command.velocity < -0.05 {
                        -1
                    } else {
                        0
                    };
                    if sign != 0 {
                        if last_sign != 0 && sign != last_sign {
                            turns_observed += 1;
                        }
                        last_sign = sign;
                    }
                }
                previous[axis] = command;
                acceleration[axis] = next_acceleration;
            }
        }
        let end = terminal(&result);
        match scenario {
            1 => {
                assert_eq!(
                    result.outcome,
                    Err(ShutdownError::Motion("MOTION_UNDERRUN"))
                );
                assert_eq!(end.sample.underruns, 1);
                faults[0] += 1;
            }
            2 => {
                assert_eq!(
                    result.outcome,
                    Err(ShutdownError::Motion("INVALID_REQUEST"))
                );
                faults[1] += 1;
            }
            _ => {
                assert_eq!(result.outcome, Ok(()));
                let mut states = result
                    .reports
                    .iter()
                    .map(|report| report.state)
                    .collect::<Vec<_>>();
                states.dedup();
                use Execution::*;
                assert_eq!(
                    states,
                    [Running, Pausing, Paused, Running, Stopping, Stopped]
                );
                let held = result.reports.iter().find(|r| r.state == Paused).unwrap();
                assert!(held.sample.cycles >= (pause + 2100) as u64);
                assert!(held.sample.settled_axes(0..2));
                assert_eq!(end.sample.sequence as usize, pause + stop - resume + 1);
                assert!(
                    turns_observed >= 3,
                    "run {runs}: {turns_observed} reversals"
                );
                reversals += turns_observed;
                pauses += 1;
            }
        }
        assert!(end.sample.settled_axes(0..2));
        if scenario != 1 && scenario != 2 {
            assert_eq!(result.commands.len(), CHUNK + 1);
        } else {
            assert_eq!(end.sample.cycles as usize, result.commands.len());
        }
        exchanges += result.commands.len();
        runs += 1;
    }
    assert!(simultaneous >= MOVING_UPDATES && moving >= simultaneous);
    assert!(faults.iter().all(|&count| count > 0));
    assert!(pauses > 0 && reversals >= 3 * pauses);
    eprintln!(
        "simultaneous_updates={simultaneous} moving={moving} exchanges={exchanges} runs={runs} starvation={} child_faults={} pauses_and_stops={pauses} reversals={reversals}",
        faults[0], faults[1]
    );
}
