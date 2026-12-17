use crate::http::{
    Service,
    commands::{CommandBody, Failure, compile_source},
};
use axum::{extract::State, response::Response};
use boundless_cnc::{Controller, Error, Prepared};
use boundless_protocol::http::v1::Auto;
use boundless_storage::{Storage, StorageError};

/**
 * Check a stored AUTO program for compilation errors.
 */
pub(in crate::http) async fn compile(
    State(service): State<Service>,
    body: CommandBody,
) -> Response {
    body.run(&service.preparation, move |body| {
        prepare(&service.cnc, &service.storage, body)?;
        Ok(())
    })
    .await
}

/**
 * Compile a stored AUTO program before asking the controller to install it.
 */
pub(in crate::http) async fn download(
    State(service): State<Service>,
    body: CommandBody,
) -> Response {
    body.run(&service.preparation, move |body| {
        let (path, program) = prepare(&service.cnc, &service.storage, body)?;
        service
            .cnc
            .download_auto(path, program)
            .map_err(|error| Failure::command(error, "download"))
    })
    .await
}

/**
 * Start or resume the selected program.
 */
pub(in crate::http) async fn play(State(service): State<Service>, body: CommandBody) -> Response {
    control(service, body, "play", Controller::play).await
}

/**
 * Request a stationary pause.
 */
pub(in crate::http) async fn pause(State(service): State<Service>, body: CommandBody) -> Response {
    control(service, body, "pause", Controller::pause).await
}

/**
 * Request a stationary stop.
 */
pub(in crate::http) async fn stop(State(service): State<Service>, body: CommandBody) -> Response {
    control(service, body, "stop", Controller::stop).await
}

/**
 * Load and compile the requested program while retaining its path for installation.
 */
fn prepare(
    cnc: &Controller,
    storage: &Storage,
    body: &CommandBody,
) -> Result<(String, Prepared), Failure> {
    let Auto { path } = body.json()?;
    let source = storage.read(&path).map_err(|error| match error {
        StorageError::InvalidPath => Failure(400, "INVALID_PATH", None),
        StorageError::Missing => Failure(404, "FILE_NOT_FOUND", None),
        StorageError::Busy => Failure(409, "FILE_BUSY", None),
        StorageError::InvalidSource => Failure::INVALID_REQUEST,
    })?;
    let program = compile_source(cnc, source, Some(&path))?;
    Ok((path, program))
}

/**
 * Run a bodyless controller command using the ordinary worker pool.
 */
async fn control(
    service: Service,
    body: CommandBody,
    name: &'static str,
    command: fn(&Controller) -> Result<(), Error>,
) -> Response {
    body.run(&service.workers, move |body| {
        body.require_empty()?;
        command(&service.cnc).map_err(|error| Failure::command(error, name))
    })
    .await
}
