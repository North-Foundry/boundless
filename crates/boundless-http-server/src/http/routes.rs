use super::{
    boundary,
    controllers::{mdi, mode, program, state},
    response,
};
use crate::socket::{self, WebSocketConfig};
use axum::{
    Router,
    extract::DefaultBodyLimit,
    middleware,
    routing::{get, post, put},
};
use boundless_cnc::Controller;
use boundless_storage::{MAX_SOURCE, Storage};
use std::sync::Arc;
use tokio::sync::{Semaphore, watch};

pub(crate) const MAX_OBSERVERS: u32 = 32;

#[derive(Clone)]
pub(crate) struct Service {
    pub cnc: Controller,
    pub(super) storage: Storage,
    pub config: WebSocketConfig,
    pub observers: Arc<Semaphore>,
    pub stopping: Option<watch::Receiver<()>>,
    pub(super) workers: Arc<Semaphore>,
    pub(super) preparation: Arc<Semaphore>,
}

/**
 * Compose only the agreed v1 routes. Independent limits protect command
 * workers and observation sessions from excessive concurrent clients.
 */
pub fn router(cnc: Controller, storage: Storage, config: WebSocketConfig) -> Router {
    routes(
        cnc,
        storage,
        config,
        Arc::new(Semaphore::new(MAX_OBSERVERS as usize)),
        None,
    )
}

/**
 * Attach optional shutdown coordination while keeping the route contract identical.
 */
pub(crate) fn routes(
    cnc: Controller,
    storage: Storage,
    config: WebSocketConfig,
    observers: Arc<Semaphore>,
    stopping: Option<watch::Receiver<()>>,
) -> Router {
    Router::new()
        .route("/api/v1/program/compile", post(program::compile))
        .route("/api/v1/program/download", post(program::download))
        .route("/api/v1/program/play", post(program::play))
        .route("/api/v1/program/pause", post(program::pause))
        .route("/api/v1/program/stop", post(program::stop))
        .route("/api/v1/mdi/compile", post(mdi::compile))
        .route("/api/v1/mdi/download", post(mdi::download))
        .route("/api/v1/mode", put(mode::update))
        .route("/api/v1/state", get(state::read))
        .route("/api/v1/state/{*path}", get(state::read))
        .route("/api/v1/ws", get(socket::upgrade))
        .fallback(|| async { response(404, "INVALID_REQUEST", None) })
        .method_not_allowed_fallback(|| async { response(405, "INVALID_REQUEST", None) })
        .layer(DefaultBodyLimit::max(MAX_SOURCE * 2))
        .layer(middleware::from_fn(boundary::check_origin_and_set_headers))
        .with_state(Service {
            cnc,
            storage,
            config,
            observers,
            stopping,
            workers: Arc::new(Semaphore::new(8)),
            preparation: Arc::new(Semaphore::new(4)),
        })
}
