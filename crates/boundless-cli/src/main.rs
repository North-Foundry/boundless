#![forbid(unsafe_code)]

mod arguments;
mod error;
mod options;
mod simulation;
mod summary;

use arguments::{Arguments, parse_arguments};
use std::error::Error;

/**
 * Parse UTF-8 CLI arguments, dispatch the request, and report failures.
 */
fn main() {
    let result = std::env::args_os()
        .skip(1)
        .map(|argument| {
            argument.into_string().map_err(|_| {
                std::io::Error::new(
                    std::io::ErrorKind::InvalidInput,
                    "command-line arguments must be valid UTF-8",
                )
            })
        })
        .collect::<Result<Vec<_>, _>>()
        .map_err(|error| -> Box<dyn Error> { Box::new(error) })
        .and_then(run);
    if let Err(error) = result {
        eprintln!("error: {error}");
        std::process::exit(2);
    }
}

/**
 * Run the selected command and print help, version, or a simulation summary.
 */
fn run(arguments: Vec<String>) -> Result<(), Box<dyn Error>> {
    match parse_arguments(&arguments)? {
        Arguments::Help => {
            println!("{}", arguments::HELP);
            Ok(())
        }
        Arguments::Version => {
            println!("boundless {}", env!("CARGO_PKG_VERSION"));
            Ok(())
        }
        Arguments::Simulate(config) => {
            let result = simulation::execute(config)?;
            println!("{}", summary::format(&result));
            Ok(())
        }
    }
}
