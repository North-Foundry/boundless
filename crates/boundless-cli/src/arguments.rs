use crate::{
    error::ArgumentError,
    options::{duration_from, parse_options, split_names},
};
use std::{path::PathBuf, time::Duration};

/**
 * Parsed application request.
 */
pub enum Arguments {
    Help,
    Version,
    Simulate(SimulationArguments),
}

/**
 * Machine and reporting settings for a single program.
 */
pub struct SimulationArguments {
    pub program: PathBuf,
    pub axes: Vec<String>,
    pub cycle: Duration,
    pub timeout: Duration,
    pub output: Option<PathBuf>,
    pub overwrite: bool,
}

pub const HELP: &str = "Usage: boundless simulate PROGRAM.nc [--axes X,Y,Z] [--cycle-ms 1] [--timeout-ms 60000] [--out TRACE.csv] [--overwrite]
       boundless --help | --version

Run standard G-code on a virtual CNC from zero (mm). Limits per axis:
100 mm/s, 1000 mm/s², 10000 mm/s³. Logical cycle 1–50 ms.
The wall-clock timeout starts at program start. CSV includes setup and idle exchanges.
Existing files require --overwrite. Capacity is timeout plus one second,
up to 1,000,000 exchanges and 8,000,000 axis pairs.";

/**
 * Parse a program followed by named options, rejecting obsolete motion flags.
 */
pub fn parse_arguments(arguments: &[String]) -> Result<Arguments, ArgumentError> {
    match arguments {
        [] => Ok(Arguments::Help),
        [flag] if matches!(flag.as_str(), "--version" | "-V") => Ok(Arguments::Version),
        [flag] if matches!(flag.as_str(), "--help" | "-h") => Ok(Arguments::Help),
        [command, flag] if command == "simulate" && matches!(flag.as_str(), "--help" | "-h") => {
            Ok(Arguments::Help)
        }
        [command, path, tokens @ ..]
            if command == "simulate" && !path.is_empty() && !path.starts_with('-') =>
        {
            let options = parse_options(tokens, &["axes", "cycle-ms", "timeout-ms", "out"])?;
            let axes = split_names(options.value("axes").unwrap_or("X,Y,Z"), "axes")?;
            let cycle = duration_from(
                options.value("cycle-ms").unwrap_or("1"),
                "cycle-ms",
                1_000_000,
            )?;
            if cycle > Duration::from_millis(50) {
                return Err(ArgumentError("--cycle-ms must be in 1..=50".into()));
            }
            let timeout = duration_from(
                options.value("timeout-ms").unwrap_or("60000"),
                "timeout-ms",
                1_000_000,
            )?;
            let output = options.value("out").map(PathBuf::from);
            if output
                .as_ref()
                .is_some_and(|path| path.as_os_str().is_empty())
                || (options.overwrite && output.is_none())
            {
                return Err(ArgumentError("provide a nonempty --out path".into()));
            }
            Ok(Arguments::Simulate(SimulationArguments {
                program: path.into(),
                axes,
                cycle,
                timeout,
                output,
                overwrite: options.overwrite,
            }))
        }
        _ => Err(ArgumentError(HELP.into())),
    }
}
