//! Observation messages for the HTTP API v1 WebSocket endpoint.

use std::collections::BTreeMap;

use serde::{Deserialize, Deserializer, Serialize};
use serde_json::Value;

#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
pub enum ClientMessage {
    Observe {
        paths: Vec<String>,
    },
    Unobserve {
        paths: Vec<String>,
    },
    #[serde(deserialize_with = "deserialize_heartbeat")]
    Heartbeat,
}

/**
 * Require an empty object after the heartbeat tag has been consumed.
 */
fn deserialize_heartbeat<'de, D: Deserializer<'de>>(deserializer: D) -> Result<(), D::Error> {
    #[derive(Deserialize)]
    #[serde(deny_unknown_fields)]
    struct HeartbeatFields {}

    HeartbeatFields::deserialize(deserializer).map(|_| ())
}

#[derive(Serialize)]
#[serde(tag = "type", rename_all = "lowercase")]
pub enum ServerMessage {
    Sync {
        payload: BTreeMap<String, Value>,
        #[serde(skip_serializing_if = "Vec::is_empty")]
        removed: Vec<String>,
    },
    Error {
        code: &'static str,
    },
    Heartbeat,
}
