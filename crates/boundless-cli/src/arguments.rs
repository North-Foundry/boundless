use std::{path::PathBuf, time::Duration};

use boundless_sdk::Scalar;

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
 * Absolute target and duration for one simulated linear movement.
 */
pub struct Movement {
    pub target: Vec<Scalar>,
    pub duration: Duration,
}

pub const HELP: &str = "Boundless simulation CLI\n\
\n\
USAGE:\n\
  boundless simulate demo --output <FILE> [--overwrite]\n\
  boundless simulate linear --axes <A,B,...> --from <N,...> --to <N,...> \\\n      --duration-ms <N> --cycle-us <N> --output <FILE> [--overwrite]\n\
  boundless --help | --version\n\
\n\
Options accept both --name value and --name=value forms.\n\
Negative and decimal coordinates are supported.";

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
                duration: Duration::from_secs(2),
            },
            Movement {
                target: vec![20.0, 10.0, 5.0],
                duration: Duration::from_secs(1),
            },
            Movement {
                target: vec![0.0, -5.0, 2.5],
                duration: Duration::from_secs(2),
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
        &["axes", "from", "to", "duration-ms", "cycle-us", "output"],
    )?;
    let axes = split_names(required(&options, "axes")?, "axes")?;
    let initial_position = split_numbers(required(&options, "from")?, "from")?;
    let target = split_numbers(required(&options, "to")?, "to")?;
    if initial_position.len() != axes.len() || target.len() != axes.len() {
        return Err(ArgumentError(
            "axes, from, and to must contain the same number of values".into(),
        ));
    }
    let duration = duration_from(required(&options, "duration-ms")?, "duration-ms", 1_000_000)?;
    let cycle_time = duration_from(required(&options, "cycle-us")?, "cycle-us", 1_000)?;
    Ok(Arguments::Simulate(SimulationArguments {
        axes,
        initial_position,
        movements: vec![Movement { target, duration }],
        cycle_time,
        output: required_path(&options, "output")?,
        overwrite: options.overwrite,
    }))
}
