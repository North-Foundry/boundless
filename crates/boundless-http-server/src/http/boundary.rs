use super::response;
use axum::{
    extract::Request,
    http::{Method, StatusCode, header},
    middleware::Next,
    response::{IntoResponse, Response},
};

/**
 * Restrict browser origins to the desktop renderer and local Vite server.
 * Deployment still requires an isolated, trusted control network.
 */
pub(super) async fn check_origin_and_set_headers(request: Request, next: Next) -> Response {
    let origin = request.headers().get(header::ORIGIN).cloned();
    if let Some(value) = &origin
        && value != "frame://app"
        && value != "http://127.0.0.1:5173"
    {
        return response(403, "INVALID_REQUEST", None);
    }
    let mut result = if request.method() == Method::OPTIONS {
        StatusCode::NO_CONTENT.into_response()
    } else {
        next.run(request).await
    };
    if result.status().is_client_error()
        && !result
            .headers()
            .get(header::CONTENT_TYPE)
            .is_some_and(|value| value == "application/json")
    {
        result = response(result.status().as_u16(), "INVALID_REQUEST", None);
    }
    let headers = result.headers_mut();
    headers.insert(header::CACHE_CONTROL, "no-store".parse().unwrap());
    if let Some(value) = origin {
        headers.insert(header::ACCESS_CONTROL_ALLOW_ORIGIN, value);
        headers.insert(
            header::ACCESS_CONTROL_ALLOW_METHODS,
            "GET, POST, PUT, OPTIONS".parse().unwrap(),
        );
        headers.insert(
            header::ACCESS_CONTROL_ALLOW_HEADERS,
            "content-type".parse().unwrap(),
        );
    }
    result
}
