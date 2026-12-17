use crate::http::{
    Service,
    commands::{CommandBody, Failure, compile_source},
};
use axum::{extract::State, response::Response};
use boundless_cnc::{Controller, Prepared};
use boundless_protocol::http::v1::Mdi;
use boundless_storage::MAX_SOURCE;

/**
 * Check submitted MDI source for compilation errors.
 */
pub(in crate::http) async fn compile(
    State(service): State<Service>,
    body: CommandBody,
) -> Response {
    body.run(&service.preparation, move |body| {
        prepare(&service.cnc, body)?;
        Ok(())
    })
    .await
}

/**
 * Compile submitted MDI source before asking the controller to install it.
 */
pub(in crate::http) async fn download(
    State(service): State<Service>,
    body: CommandBody,
) -> Response {
    body.run(&service.preparation, move |body| {
        let program = prepare(&service.cnc, body)?;
        service
            .cnc
            .download_mdi(program)
            .map_err(|error| Failure::command(error, "download"))
    })
    .await
}

/**
 * Compile submitted source within the MDI byte limit.
 */
fn prepare(cnc: &Controller, body: &CommandBody) -> Result<Prepared, Failure> {
    let Mdi { source } = body.json()?;
    if source.len() > MAX_SOURCE {
        return Err(Failure::INVALID_REQUEST);
    }
    compile_source(cnc, source, None)
}
