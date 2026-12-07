use std::{path::PathBuf, time::Duration};

use boundless_sdk::{FeedRate, FeedUnit, MotionTiming, Scalar};

use crate::error::ArgumentError;
use crate::options::{
    duration_from, parse_options, required, required_path, split_names, split_numbers,
};

/**
 * Parsed top-level CLI action.
 */
pub enum Arguments {
    Help,
    Version,
    Simulate(SimulationArguments),
}

/**
 * Validated settings shared by simulation commands.
 */
pub struct SimulationArguments {
    pub axes: Vec<String>,
    pub initial_position: Vec<Scalar>,
    pub movements: Vec<Movement>,
    pub cycle_time: Duration,
    pub output: PathBuf,
    pub overwrite: bool,
}

/**
 * Absolute target and requested timing for one simulated linear movement.
 */
pub struct Movement {
    pub target: Vec<Scalar>,
    pub timing: MotionTiming,
}

pub const HELP: &str = "Boundless simulation CLI\n\
\n\
USAGE:\n\
  boundless simulate demo --output <FILE> [--overwrite]\n\
  boundless simulate linear --axes <A,B,...> --from <N,...> --to <N,...> \\\n      (--duration-ms <N> | --feed <N> --feed-unit <UNIT>) --cycle-us <N> --output <FILE> [--overwrite]\n\
  boundless --help | --version\n\
\n\
Options accept both --name value and --name=value forms.\n\
Linear feed units: mm/min, mm/s. Negative and decimal coordinates are supported.";

/**
 * Parse top-level help, version, demo, and linear invocation forms.
 */
pub fn parse_arguments(arguments: &[String]) -> Result<Arguments, ArgumentError> {
    match arguments {
        [flag] if is_help(flag) => Ok(Arguments::Help),
        [flag] if flag == "--version" => Ok(Arguments::Version),
        [command, flag] if command == "simulate" && is_help(flag) => Ok(Arguments::Help),
        [command, mode, rest @ ..] if command == "simulate" => match mode.as_str() {
            "demo" | "linear" if matches!(rest, [flag] if is_help(flag)) => Ok(Arguments::Help),
            "demo" => parse_demo(rest),
            "linear" => parse_linear(rest),
            _ => Err(ArgumentError(
                "expected simulation command `demo` or `linear`".into(),
            )),
        },
        _ => Err(ArgumentError(
            "expected `simulate demo` or `simulate linear`; use --help for usage".into(),
        )),
    }
}

/**
 * Recognize the supported help flags.
 */
fn is_help(option: &str) -> bool {
    matches!(option, "--help" | "-h")
}

/**
 * Parse demo options and use the built-in three-axis movement sequence.
 */
fn parse_demo(tokens: &[String]) -> Result<Arguments, ArgumentError> {
    let options = parse_options(tokens, &["output"])?;
    let output = required_path(&options, "output")?;
    Ok(Arguments::Simulate(SimulationArguments {
        axes: vec!["X".into(), "Y".into(), "Z".into()],
        initial_position: vec![0.0; 3],
        movements: vec![
            Movement {
                target: vec![10.0, 10.0, 10.0],
                timing: Duration::from_secs(2).into(),
            },
            Movement {
                target: vec![20.0, 10.0, 5.0],
                timing: Duration::from_secs(1).into(),
            },
            Movement {
                target: vec![0.0, -5.0, 2.5],
                timing: Duration::from_secs(2).into(),
            },
        ],
        cycle_time: Duration::from_millis(1),
        output,
        overwrite: options.overwrite,
    }))
}

/**
 * Parse and validate configurable linear movement options.
 */
fn parse_linear(tokens: &[String]) -> Result<Arguments, ArgumentError> {
    let options = parse_options(
        tokens,
        &[
            "axes",
            "from",
            "to",
            "duration-ms",
            "feed",
            "feed-unit",
            "cycle-us",
            "output",
        ],
    )?;
    let axes = split_names(required(&options, "axes")?, "axes")?;
    let initial_position = split_numbers(required(&options, "from")?, "from")?;
    let target = split_numbers(required(&options, "to")?, "to")?;
    if initial_position.len() != axes.len() || target.len() != axes.len() {
        return Err(ArgumentError(
            "axes, from, and to must contain the same number of values".into(),
        ));
    }
    let timing = match (
        options.value("duration-ms"),
        options.value("feed"),
        options.value("feed-unit"),
    ) {
        (Some(_), Some(_), _) => {
            return Err(ArgumentError(
                "`--duration-ms` and `--feed` are mutually exclusive; provide exactly one".into(),
            ));
        }
        (_, None, Some(_)) => {
            return Err(ArgumentError(
                "`--feed-unit` requires feed programming with `--feed`".into(),
            ));
        }
        (None, None, None) => {
            return Err(ArgumentError(
                "provide exactly one of `--duration-ms` or `--feed`".into(),
            ));
        }
        (Some(value), None, None) => duration_from(value, "duration-ms", 1_000_000)?.into(),
        (None, Some(_), None) => {
            return Err(ArgumentError("`--feed` requires `--feed-unit`".into()));
        }
        (None, Some(value), Some(unit)) => {
            let unit = match unit {
                "mm/min" => FeedUnit::MillimetersPerMinute,
                "mm/s" => FeedUnit::MillimetersPerSecond,
                "deg/min" | "deg/s" => {
                    return Err(ArgumentError(format!(
                        "angular feed unit `{unit}` is incompatible with the linear axes in this command"
                    )));
                }
                _ => {
                    return Err(ArgumentError(format!(
                        "invalid feed unit `{unit}`; expected `mm/min`, `mm/s`, `deg/min`, or `deg/s`"
                    )));
                }
            };
            let value = value
                .parse::<Scalar>()
                .map_err(|_| ArgumentError("`--feed` must be a positive finite number".into()))?;
            let feed = FeedRate::new(value, unit)
                .map_err(|error| ArgumentError(format!("invalid `--feed` value: {error}")))?;
            feed.into()
        }
    };
    let cycle_time = duration_from(required(&options, "cycle-us")?, "cycle-us", 1_000)?;
    Ok(Arguments::Simulate(SimulationArguments {
        axes,
        initial_position,
        movements: vec![Movement { target, timing }],
        cycle_time,
        output: required_path(&options, "output")?,
        overwrite: options.overwrite,
    }))
}
