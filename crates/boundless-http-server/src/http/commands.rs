use super::response;
use axum::{
    body::Bytes,
    extract::{FromRequest, Request},
    http::{Uri, header},
    response::{IntoResponse, Response},
};
use boundless_cnc::{Controller, Error, Prepared};
use serde::de::DeserializeOwned;
use serde_json::{Value, json};
use std::sync::Arc;
use tokio::sync::Semaphore;

pub(super) struct CommandBody {
    uri: Uri,
    bytes: Bytes,
}

impl<S: Send + Sync> FromRequest<S> for CommandBody {
    type Rejection = Response;

    /**
     * Apply the body limit and require the v1 JSON media type for nonempty commands.
     */
    async fn from_request(request: Request, state: &S) -> Result<Self, Self::Rejection> {
        let uri = request.uri().clone();
        let is_json = request
            .headers()
            .get(header::CONTENT_TYPE)
            .and_then(|value| value.to_str().ok())
            .is_some_and(|value| value.split(';').next() == Some("application/json"));
        let bytes = Bytes::from_request(request, state)
            .await
            .map_err(IntoResponse::into_response)?;
        if !bytes.is_empty() && !is_json {
            return Err(Failure::INVALID_REQUEST.into_response());
        }
        Ok(Self { uri, bytes })
    }
}

impl CommandBody {
    /**
     * Decode the exact request shape defined by the v1 protocol.
     */
    pub(super) fn json<T: DeserializeOwned>(&self) -> Result<T, Failure> {
        serde_json::from_slice(&self.bytes).map_err(|_| Failure::INVALID_REQUEST)
    }

    /**
     * Reject a body on a command that takes no arguments.
     */
    pub(super) fn require_empty(&self) -> Result<(), Failure> {
        if self.bytes.is_empty() {
            Ok(())
        } else {
            Err(Failure::INVALID_REQUEST)
        }
    }

    /**
     * Offload synchronous work and retain the selected pool permit until it finishes.
     */
    pub(super) async fn run(
        self,
        pool: &Arc<Semaphore>,
        execute: impl FnOnce(&Self) -> Result<(), Failure> + Send + 'static,
    ) -> Response {
        let Ok(permit) = pool.clone().try_acquire_owned() else {
            return Failure::SERVER_BUSY.into_response();
        };
        tokio::task::spawn_blocking(move || {
            let _permit = permit;
            let result = match execute(&self) {
                Ok(()) => response(200, "OK", None),
                Err(failure) => failure.into_response(),
            };
            tracing::info!(
                operation = self.uri.path(),
                status = result.status().as_u16(),
                "command finished"
            );
            result
        })
        .await
        .unwrap_or_else(|_| Failure::INTERNAL_ERROR.into_response())
    }
}

pub(super) struct Failure(pub u16, pub &'static str, pub Option<Value>);

impl Failure {
    pub(super) const INVALID_REQUEST: Self = Self(400, "INVALID_REQUEST", None);
    const SERVER_BUSY: Self = Self(503, "SERVER_BUSY", None);
    const INTERNAL_ERROR: Self = Self(500, "INTERNAL_ERROR", None);

    /**
     * Map an execution rejection with the command name required by the v1 protocol.
     */
    pub(super) fn command(error: Error, command: &'static str) -> Self {
        match error {
            Error::Inhibited => Self(409, "COMMAND_INHIBITED", Some(json!({"command":command}))),
            error => Self::controller(error),
        }
    }

    /**
     * Map controller failures shared by the command endpoints.
     */
    pub(super) fn controller(error: Error) -> Self {
        match error {
            Error::Empty => Self(409, "PROGRAM_NOT_LOADED", None),
            Error::Unavailable => Self::SERVER_BUSY,
            _ => Self::INTERNAL_ERROR,
        }
    }
}

impl IntoResponse for Failure {
    /**
     * Render a failure using the shared v1 envelope.
     */
    fn into_response(self) -> Response {
        response(self.0, self.1, self.2)
    }
}

/**
 * Compile source and include the storage path in file-backed diagnostics.
 */
pub(super) fn compile_source(
    cnc: &Controller,
    source: String,
    path: Option<&str>,
) -> Result<Prepared, Failure> {
    cnc.compile(source).map_err(|diagnostic| {
        let mut details = json!({"line":diagnostic.line,"column":diagnostic.column});
        if let Some(path) = path {
            details["path"] = json!(path);
        }
        tracing::warn!(
            code = diagnostic.code,
            line = diagnostic.line,
            "compilation failed"
        );
        Failure(
            422,
            "COMPILATION_FAILED",
            Some(json!({
                "diagnostics": [{"severity":"error","code":diagnostic.code,"payload":details}]
            })),
        )
    })
}
