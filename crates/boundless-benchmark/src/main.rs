//! Standalone historical benchmark orchestrator and reporter.

use std::process;

fn main() {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let current_dir = std::env::current_dir().unwrap_or_else(|error| {
        eprintln!("boundless-benchmark: cannot resolve the current directory: {error}");
        process::exit(2);
    });
    match boundless_benchmark::cli::run(arguments, &current_dir) {
        Ok(code) => process::exit(code),
        Err(error) => {
            eprintln!("boundless-benchmark: {}", error.message);
            process::exit(error.code);
        }
    }
}
