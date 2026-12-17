use crate::http::{
    Service,
    commands::{CommandBody, Failure},
};
use axum::{extract::State, response::Response};
use boundless_cnc::{Error, Mode};
use boundless_protocol::http::v1::ModeRequest;

/**
 * Change the operating mode when the controller permits the transition.
 */
pub(in crate::http) async fn update(State(service): State<Service>, body: CommandBody) -> Response {
    body.run(&service.workers, move |body| {
        let ModeRequest { mode } = body.json()?;
        let mode = match mode.as_str() {
            "auto" => Mode::Auto,
            "manual" => Mode::Manual,
            "mdi" => Mode::Mdi,
            _ => return Err(Failure(400, "INVALID_MODE", None)),
        };
        service.cnc.mode(mode).map_err(|error| match error {
            Error::Inhibited => Failure(409, "MODE_CHANGE_INHIBITED", None),
            error => Failure::controller(error),
        })
    })
    .await
}
