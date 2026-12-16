#![forbid(unsafe_code)]

mod mounted_root;
mod programs;
mod request;

use std::io::{self, Read, Write};

use boundless_storage::MAX_SOURCE;
use serde_json::{Value, json};

use mounted_root::open_root;
use request::{Failure, Request};

const MAX_REQUEST_BYTES: usize = MAX_SOURCE * 2 + 64 * 1024;

/**
 * Read one bounded JSON request from stdin and write exactly one JSON response
 * to stdout. Operational errors are returned as data rather than stderr text.
 */
fn main() {
    let response = process_request();
    let mut output = io::stdout().lock();
    let _ = serde_json::to_writer(&mut output, &response);
    let _ = output.write_all(b"\n");
}

/**
 * Validate and dispatch a request, preserving a small stable response shape.
 */
fn process_request() -> Value {
    match read_request().and_then(dispatch) {
        Ok(value) => json!({"ok": true, "value": value}),
        Err(Failure(code)) => json!({"ok": false, "code": code}),
    }
}

/**
 * Read the bounded request without allowing an untrusted stdin writer to grow
 * memory indefinitely.
 */
fn read_request() -> Result<Request, Failure> {
    let mut bytes = Vec::with_capacity(1024);
    io::stdin()
        .take((MAX_REQUEST_BYTES + 1) as u64)
        .read_to_end(&mut bytes)
        .map_err(Failure::from)?;
    if bytes.len() > MAX_REQUEST_BYTES {
        return Err(Failure("TOO_LARGE"));
    }
    request::decode(&bytes)
}

/**
 * Execute a validated request and serialize its result for the desktop client.
 */
fn dispatch(request: Request) -> Result<Value, Failure> {
    match request {
        Request::Identify { root_path } => {
            let root = open_root(&root_path, None)?;
            Ok(json!({"identity": root.identity}))
        }
        Request::List(path) => {
            let entries = programs::list(&path.directory, &path.components)?;
            serde_json::to_value(entries).map_err(|_| Failure("IO_ERROR"))
        }
        Request::Read(path) => {
            let program = programs::read_program(&path.directory, &path.components)?;
            serde_json::to_value(program).map_err(|_| Failure("IO_ERROR"))
        }
        Request::Save {
            path,
            source,
            revision,
        } => {
            let program = programs::save_program(
                &path.directory,
                &path.components,
                &source,
                revision.as_deref(),
            )?;
            serde_json::to_value(program).map_err(|_| Failure("IO_ERROR"))
        }
    }
}
