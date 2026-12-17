//! HTTP and WebSocket adapters for an independently runnable CNC controller.
#![forbid(unsafe_code)]
mod http;
mod server;
mod socket;
pub use http::router;
pub use server::serve;
pub use socket::WebSocketConfig;
