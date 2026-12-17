use crate::http::{Service, response};
use axum::{
    extract::{
        State,
        ws::{Message, WebSocket, WebSocketUpgrade},
    },
    response::Response,
};
use boundless_protocol::http::v1::websocket::{ClientMessage, ServerMessage};
use boundless_state::{Batch, Observer};
use serde::Deserialize;
use std::{collections::BTreeSet, time::Duration};
use tokio::time::{Instant, MissedTickBehavior, interval, timeout};

/**
 * Timing settings for a state observation session.
 */
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct WebSocketConfig {
    /// Interval between polls for registry updates, in milliseconds.
    pub publish_interval_ms: u64,
    /// Interval between server heartbeat messages, in milliseconds.
    pub heartbeat_ms: u64,
    /// Deadline for a client heartbeat or a socket write, in milliseconds.
    pub timeout_ms: u64,
}

impl Default for WebSocketConfig {
    /**
     * Publish at most fifty periodic batches per second.
     */
    fn default() -> Self {
        Self {
            publish_interval_ms: 20,
            heartbeat_ms: 5000,
            timeout_ms: 15000,
        }
    }
}

/**
 * Allocate one observation cursor per accepted connection.
 */
pub(crate) async fn upgrade(State(service): State<Service>, ws: WebSocketUpgrade) -> Response {
    let Ok(permit) = service.observers.try_acquire_owned() else {
        return response(503, "SERVER_BUSY", None);
    };
    ws.max_message_size(16384)
        .max_frame_size(16384)
        .on_upgrade(move |socket| async move {
            let _permit = permit;
            tracing::info!("observer connected");
            let observation = observe(socket, service.cnc.registry().observer(), service.config);
            if let Some(mut stopping) = service.stopping {
                tokio::select! {
                    _ = stopping.changed() => {},
                    _ = observation => {},
                }
            } else {
                observation.await;
            }
            tracing::info!("observer disconnected");
        })
}

/**
 * A single writer provides ordering. Slow consumers coalesce changes in
 * the registry and disconnect if writing a batch exceeds the deadline.
 */
async fn observe(mut socket: WebSocket, observer: Observer, config: WebSocketConfig) {
    let mut roots = BTreeSet::<String>::new();
    let mut publish = interval(Duration::from_millis(config.publish_interval_ms.max(1)));
    let mut heartbeat = interval(Duration::from_millis(config.heartbeat_ms.max(1)));
    let tolerance = Duration::from_millis(config.timeout_ms.max(1));
    heartbeat.set_missed_tick_behavior(MissedTickBehavior::Skip);
    publish.set_missed_tick_behavior(MissedTickBehavior::Skip);
    heartbeat.tick().await;
    let mut last_heartbeat = Instant::now();
    loop {
        let outgoing = tokio::select! {
            _ = tokio::time::sleep_until(last_heartbeat + tolerance) => return,
            _ = heartbeat.tick() => ServerMessage::Heartbeat,
            _ = publish.tick() => {
                if roots.is_empty() {
                    continue;
                }
                let Ok(batch) = observer.poll() else {
                    return;
                };
                if batch.payload.is_empty() && batch.removed.is_empty() {
                    continue;
                }
                sync(batch)
            }
            incoming = socket.recv() => {
                let message = match incoming {
                    Some(Ok(Message::Text(text))) => serde_json::from_str::<ClientMessage>(&text).ok(),
                    Some(Ok(Message::Ping(_) | Message::Pong(_))) => continue,
                    Some(Ok(Message::Binary(_))) => None,
                    _ => return,
                };
                match message {
                    Some(ClientMessage::Heartbeat) => {
                        last_heartbeat = Instant::now();
                        continue;
                    }
                    Some(ClientMessage::Observe { paths })
                        if !paths.is_empty() && paths.len() <= 128 =>
                    {
                        let mut updated = roots.clone();
                        updated.extend(paths.iter().cloned());
                        // Update the session roots only after the registry accepts the request.
                        if updated.len() > 128 || paths.iter().any(|path| path.len() > 512) {
                            ServerMessage::Error { code: "INVALID_REQUEST" }
                        } else if let Ok(batch) = observer.observe(&paths) {
                            roots = updated;
                            sync(batch)
                        } else {
                            ServerMessage::Error { code: "INVALID_PATH" }
                        }
                    }
                    Some(ClientMessage::Unobserve { paths })
                        if !paths.is_empty() && paths.len() <= 128 =>
                    {
                        if observer.unobserve(&paths).is_err() {
                            ServerMessage::Error { code: "INVALID_PATH" }
                        } else {
                            for path in paths {
                                roots.remove(&path);
                            }
                            continue;
                        }
                    }
                    _ => ServerMessage::Error { code: "INVALID_REQUEST" },
                }
            }
        };
        let Ok(text) = serde_json::to_string(&outgoing) else {
            return;
        };
        if !matches!(
            timeout(tolerance, socket.send(Message::Text(text.into()))).await,
            Ok(Ok(()))
        ) {
            return;
        }
    }
}

/**
 * Encode removals separately from nullable leaf replacements.
 */
fn sync(batch: Batch) -> ServerMessage {
    ServerMessage::Sync {
        payload: batch.payload,
        removed: batch.removed,
    }
}
