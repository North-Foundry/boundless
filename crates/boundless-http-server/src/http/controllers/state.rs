use crate::http::{Service, response};
use axum::{
    extract::{OriginalUri, State},
    response::Response,
};
use serde_json::json;

/**
 * Read a coherent branch or leaf without caching the result.
 */
pub(in crate::http) async fn read(
    State(service): State<Service>,
    OriginalUri(uri): OriginalUri,
) -> Response {
    let path = uri.path().strip_prefix("/api/v1/state").unwrap_or("");
    let path = if path.is_empty() { "/" } else { path };
    match service.cnc.registry().read(path) {
        Ok(value) => response(200, "OK", Some(value)),
        Err(boundless_state::Error::MissingPath(_)) => {
            response(404, "NODE_NOT_FOUND", Some(json!({"path":path})))
        }
        Err(boundless_state::Error::InvalidPath(_)) => response(400, "INVALID_PATH", None),
        _ => response(500, "INTERNAL_ERROR", None),
    }
}
