use crate::{
    WebSocketConfig,
    http::{MAX_OBSERVERS, routes},
};
use boundless_cnc::Controller;
use boundless_storage::Storage;
use std::{io, sync::Arc};
use tokio::{
    net::TcpListener,
    sync::{Semaphore, watch},
};

/**
 * Serve the supplied controller until shutdown is requested. Drain HTTP
 * requests and close upgraded observation sessions before returning.
 */
pub async fn serve(
    listener: TcpListener,
    cnc: Controller,
    storage: Storage,
    config: WebSocketConfig,
    shutdown: impl Future<Output = ()> + Send + 'static,
) -> io::Result<()> {
    let (stop_observers, stopping) = watch::channel(());
    let observers = Arc::new(Semaphore::new(MAX_OBSERVERS as usize));
    let router = routes(cnc, storage, config, observers.clone(), Some(stopping));
    let result = axum::serve(listener, router)
        .with_graceful_shutdown(async {
            shutdown.await;
            drop(stop_observers);
        })
        .await;
    // Axum drains HTTP connections. Upgraded sessions hold permits until exit.
    let _drained = observers.acquire_many(MAX_OBSERVERS).await;
    result
}
