use axum::{
    Json,
    http::StatusCode,
    response::{IntoResponse, Response},
};
use boundless_protocol::http::v1::Envelope;
use serde_json::Value;

/**
 * Preserve an explicit JSON null payload separately from an absent payload.
 */
pub(crate) fn response(status: u16, code: &'static str, payload: Option<Value>) -> Response {
    (
        StatusCode::from_u16(status).unwrap(),
        Json(Envelope {
            status: if status == 200 { "ok" } else { "error" },
            code,
            payload,
        }),
    )
        .into_response()
}
