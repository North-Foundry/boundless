use axum::{
    Router,
    body::{Body, to_bytes},
    http::{Request, Response, StatusCode},
};
use boundless_cnc::{Axis, Configuration, Controller, Limits, Mode};
use boundless_http_server::{WebSocketConfig, router};
use boundless_standard::VirtualBus;
use boundless_storage::{MAX_SOURCE, Storage};
use futures_util::{SinkExt, StreamExt};
use serde_json::{Value, json};
use std::{net::SocketAddr, time::Duration};
use tempfile::TempDir;
use tokio::{net::TcpListener, task::JoinHandle, time::timeout};
use tokio_tungstenite::{MaybeTlsStream, WebSocketStream, connect_async, tungstenite::Message};
use tower::ServiceExt;

type ClientSocket = WebSocketStream<MaybeTlsStream<tokio::net::TcpStream>>;

struct RunningServer {
    address: SocketAddr,
    controller: Controller,
    task: JoinHandle<()>,
    _system_root: TempDir,
    _user_root: TempDir,
}

impl Drop for RunningServer {
    /**
     * Stop the per-test listener so no detached transport tasks leak into
     * later integration cases.
     */
    fn drop(&mut self) {
        self.task.abort();
    }
}

/**
 * Build the same deterministic, two-axis virtual machine used by lifecycle
 * integration tests.
 */
fn machine() -> Controller {
    Controller::builder(
        Configuration {
            id: "transport-test".into(),
            axes: ["X", "U"]
                .map(|id| Axis {
                    id: id.into(),
                    initial: 0.0,
                })
                .into(),
            limits: Limits {
                velocity: 100.0,
                acceleration: 1_000.0,
                jerk: 10_000.0,
                cycle: Duration::from_millis(1),
            },
        },
        VirtualBus::default(),
        boundless_cnc::MotionConfig::default(),
    )
    .dialect(|names| boundless_runtime::Runtime::new(names, boundless_standard::dialects::standard))
    .build()
    .unwrap()
}

/**
 * Create both storage roots and serve a real Axum listener on an ephemeral
 * loopback port so the same router supports HTTP and WebSocket tests.
 */
async fn server(config: WebSocketConfig) -> RunningServer {
    let system_root = tempfile::tempdir().unwrap();
    let user_root = tempfile::tempdir().unwrap();
    std::fs::create_dir_all(user_root.path().join("programs")).unwrap();
    std::fs::write(
        user_root.path().join("programs/main.bl"),
        "G90 G01 X10 F600",
    )
    .unwrap();
    std::fs::write(user_root.path().join("programs/invalid.bl"), "G99 X10").unwrap();
    let controller = machine();
    let storage = Storage::new(system_root.path(), user_root.path()).unwrap();
    let app = router(controller.clone(), storage, config);
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let address = listener.local_addr().unwrap();
    let task = tokio::spawn(async move {
        axum::serve(listener, app).await.unwrap();
    });
    RunningServer {
        address,
        controller,
        task,
        _system_root: system_root,
        _user_root: user_root,
    }
}

/**
 * Submit one request directly through Tower while preserving an exact JSON
 * body and content type when supplied.
 */
async fn send(app: &Router, method: &str, path: &str, body: Option<Value>) -> Response<Body> {
    let mut request = Request::builder().method(method).uri(path);
    let request_body = match body {
        Some(value) => {
            request = request.header("content-type", "application/json");
            Body::from(value.to_string())
        }
        None => Body::empty(),
    };
    app.clone()
        .oneshot(request.body(request_body).unwrap())
        .await
        .unwrap()
}

/**
 * Decode a response envelope after asserting its exact HTTP status.
 */
async fn envelope(response: Response<Body>, status: StatusCode) -> Value {
    assert_eq!(response.status(), status);
    let bytes = to_bytes(response.into_body(), 1024 * 1024).await.unwrap();
    serde_json::from_slice(&bytes).unwrap()
}

/**
 * Open a WebSocket connection to the HTTP server's versioned observation
 * endpoint.
 */
async fn connect(address: SocketAddr) -> ClientSocket {
    let (socket, response) = connect_async(format!("ws://{address}/api/v1/ws"))
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::SWITCHING_PROTOCOLS);
    socket
}

/**
 * Send a protocol message encoded as JSON text.
 */
async fn ws_send(socket: &mut ClientSocket, value: Value) {
    socket
        .send(Message::Text(value.to_string().into()))
        .await
        .unwrap();
}

/**
 * Receive and decode the next text protocol message within a bounded test
 * deadline.
 */
async fn ws_receive(socket: &mut ClientSocket) -> Value {
    let message = timeout(Duration::from_secs(2), socket.next())
        .await
        .expect("WebSocket response timed out")
        .expect("WebSocket closed before a response")
        .expect("WebSocket transport failed");
    let Message::Text(text) = message else {
        panic!("expected a text protocol message, received {message:?}");
    };
    serde_json::from_str(&text).unwrap()
}

/**
 * Observe paths and return the initial synchronization message.
 */
async fn observe(socket: &mut ClientSocket, paths: &[&str]) -> Value {
    ws_send(socket, json!({"type":"observe", "paths":paths})).await;
    let message = ws_receive(socket).await;
    assert_eq!(message["type"], "sync", "{message}");
    message
}

/**
 * Read messages until the predicate matches, failing with a finite deadline
 * rather than hanging the integration suite.
 */
async fn ws_until(socket: &mut ClientSocket, predicate: impl Fn(&Value) -> bool) -> Value {
    timeout(Duration::from_secs(2), async {
        loop {
            let message = ws_receive(socket).await;
            if predicate(&message) {
                return message;
            }
        }
    })
    .await
    .expect("expected WebSocket state message did not arrive")
}

/**
 * Verify full-state and nested-path GET contracts, envelopes, cache policy,
 * and missing-node diagnostics.
 */
#[tokio::test]
async fn http_state_reads_return_consistent_envelopes_and_missing_paths() {
    let machine = server(WebSocketConfig::default()).await;
    let app = router(
        machine.controller.clone(),
        Storage::new(machine._system_root.path(), machine._user_root.path()).unwrap(),
        WebSocketConfig::default(),
    );

    let full = send(&app, "GET", "/api/v1/state", None).await;
    assert_eq!(full.headers()["cache-control"], "no-store");
    let full = envelope(full, StatusCode::OK).await;
    assert_eq!(full["status"], "ok");
    assert_eq!(full["code"], "OK");
    assert_eq!(full["payload"]["cnc"]["mode"], "manual");
    assert_eq!(full["payload"]["cnc"]["execution"], "empty");
    assert_eq!(full["payload"]["motion"]["axes"]["X"]["actual"], 0.0);
    assert_eq!(full["payload"]["motion"]["axes"]["U"]["commanded"], 0.0);

    let branch = send(&app, "GET", "/api/v1/state/motion/axes/X", None).await;
    let branch = envelope(branch, StatusCode::OK).await;
    assert_eq!(branch["payload"]["actual"], 0.0);
    assert_eq!(branch["payload"]["velocity"], 0.0);

    let leaf = send(&app, "GET", "/api/v1/state/cnc/mode", None).await;
    assert_eq!(envelope(leaf, StatusCode::OK).await["payload"], "manual");

    let missing = send(&app, "GET", "/api/v1/state/motion/axes/W", None).await;
    let missing = envelope(missing, StatusCode::NOT_FOUND).await;
    assert_eq!(
        missing,
        json!({"status":"error", "code":"NODE_NOT_FOUND", "payload":{"path":"/motion/axes/W"}})
    );

    let malformed = send(&app, "GET", "/api/v1/state/motion//axes", None).await;
    let malformed = envelope(malformed, StatusCode::BAD_REQUEST).await;
    assert_eq!(malformed["code"], "INVALID_PATH");
}

/**
 * Verify every compile/download request shape, isolated AUTO and MDI buffers,
 * storage errors, and structured source diagnostics.
 */
#[tokio::test]
async fn http_compile_download_and_diagnostics_preserve_buffer_isolation() {
    let machine = server(WebSocketConfig::default()).await;
    let app = router(
        machine.controller.clone(),
        Storage::new(machine._system_root.path(), machine._user_root.path()).unwrap(),
        WebSocketConfig::default(),
    );

    let auto_compile = send(
        &app,
        "POST",
        "/api/v1/program/compile",
        Some(json!({"path":"user/programs/main.bl"})),
    )
    .await;
    assert_eq!(envelope(auto_compile, StatusCode::OK).await["code"], "OK");
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/auto/loaded")
            .unwrap(),
        false
    );

    let mdi_compile = send(
        &app,
        "POST",
        "/api/v1/mdi/compile",
        Some(json!({"source":"G90 G01 U20 F600"})),
    )
    .await;
    assert_eq!(envelope(mdi_compile, StatusCode::OK).await["code"], "OK");
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/mdi/loaded")
            .unwrap(),
        false
    );

    let auto_download = send(
        &app,
        "POST",
        "/api/v1/program/download",
        Some(json!({"path":"user/programs/main.bl"})),
    )
    .await;
    assert_eq!(envelope(auto_download, StatusCode::OK).await["code"], "OK");
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/auto/path")
            .unwrap(),
        "user/programs/main.bl"
    );
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/mdi/loaded")
            .unwrap(),
        false
    );
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/execution")
            .unwrap(),
        "empty"
    );
    let auto_mode = send(&app, "PUT", "/api/v1/mode", Some(json!({"mode":"auto"}))).await;
    assert_eq!(envelope(auto_mode, StatusCode::OK).await["code"], "OK");
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/execution")
            .unwrap(),
        "ready"
    );

    let mdi_download = send(
        &app,
        "POST",
        "/api/v1/mdi/download",
        Some(json!({"source":"G90 G01 U20 F600"})),
    )
    .await;
    assert_eq!(envelope(mdi_download, StatusCode::OK).await["code"], "OK");
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/auto/path")
            .unwrap(),
        "user/programs/main.bl"
    );
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/mdi/source")
            .unwrap(),
        "G90 G01 U20 F600"
    );
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/execution")
            .unwrap(),
        "ready"
    );

    let invalid_program = send(
        &app,
        "POST",
        "/api/v1/program/compile",
        Some(json!({"path":"user/programs/invalid.bl"})),
    )
    .await;
    let invalid_program = envelope(invalid_program, StatusCode::UNPROCESSABLE_ENTITY).await;
    assert_eq!(invalid_program["code"], "COMPILATION_FAILED");
    let diagnostic = &invalid_program["payload"]["diagnostics"][0];
    assert_eq!(diagnostic["severity"], "error");
    assert_eq!(diagnostic["code"], "gcode.unknown_instruction");
    assert_eq!(diagnostic["payload"]["path"], "user/programs/invalid.bl");
    assert_eq!(diagnostic["payload"]["line"], 1);

    let missing_file = send(
        &app,
        "POST",
        "/api/v1/program/download",
        Some(json!({"path":"user/programs/missing.bl"})),
    )
    .await;
    assert_eq!(
        envelope(missing_file, StatusCode::NOT_FOUND).await["code"],
        "FILE_NOT_FOUND"
    );

    let traversal = send(
        &app,
        "POST",
        "/api/v1/program/compile",
        Some(json!({"path":"user/../secret.bl"})),
    )
    .await;
    assert_eq!(
        envelope(traversal, StatusCode::BAD_REQUEST).await["code"],
        "INVALID_PATH"
    );
}

/**
 * Verify modes and command completion semantics, including command inhibition
 * while running and preservation of both loaded buffers after Stop.
 */
#[tokio::test]
async fn http_modes_and_execution_controls_wait_for_controller_transitions() {
    let machine = server(WebSocketConfig::default()).await;
    let app = router(
        machine.controller.clone(),
        Storage::new(machine._system_root.path(), machine._user_root.path()).unwrap(),
        WebSocketConfig::default(),
    );
    for (path, body) in [
        (
            "/api/v1/program/download",
            json!({"path":"user/programs/main.bl"}),
        ),
        (
            "/api/v1/mdi/download",
            json!({"source":"G90 G01 U500 F600"}),
        ),
    ] {
        assert_eq!(
            envelope(send(&app, "POST", path, Some(body)).await, StatusCode::OK).await["code"],
            "OK"
        );
    }

    let invalid_mode = send(&app, "PUT", "/api/v1/mode", Some(json!({"mode":"jog"}))).await;
    assert_eq!(
        envelope(invalid_mode, StatusCode::BAD_REQUEST).await["code"],
        "INVALID_MODE"
    );
    let mdi = send(&app, "PUT", "/api/v1/mode", Some(json!({"mode":"mdi"}))).await;
    assert_eq!(envelope(mdi, StatusCode::OK).await["code"], "OK");

    let play = send(&app, "POST", "/api/v1/program/play", None).await;
    assert_eq!(envelope(play, StatusCode::OK).await["code"], "OK");
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/execution")
            .unwrap(),
        "running"
    );

    let inhibited_mode = send(&app, "PUT", "/api/v1/mode", Some(json!({"mode":"auto"}))).await;
    assert_eq!(
        envelope(inhibited_mode, StatusCode::CONFLICT).await["code"],
        "MODE_CHANGE_INHIBITED"
    );
    let inhibited_download = send(
        &app,
        "POST",
        "/api/v1/mdi/download",
        Some(json!({"source":"G90 G01 X5 F500"})),
    )
    .await;
    assert_eq!(
        envelope(inhibited_download, StatusCode::CONFLICT).await["code"],
        "COMMAND_INHIBITED"
    );

    let pause = send(&app, "POST", "/api/v1/program/pause", None).await;
    assert_eq!(envelope(pause, StatusCode::OK).await["code"], "OK");
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/execution")
            .unwrap(),
        "paused"
    );
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/motion/axes/U/velocity")
            .unwrap(),
        0.0
    );

    let resume = send(&app, "POST", "/api/v1/program/play", None).await;
    assert_eq!(envelope(resume, StatusCode::OK).await["code"], "OK");
    let stop = send(&app, "POST", "/api/v1/program/stop", None).await;
    assert_eq!(envelope(stop, StatusCode::OK).await["code"], "OK");
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/execution")
            .unwrap(),
        "stopped"
    );
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/auto/path")
            .unwrap(),
        "user/programs/main.bl"
    );
    assert_eq!(
        machine
            .controller
            .registry()
            .read("/cnc/mdi/source")
            .unwrap(),
        "G90 G01 U500 F600"
    );

    let no_program = server(WebSocketConfig::default()).await;
    let empty_app = router(
        no_program.controller.clone(),
        Storage::new(no_program._system_root.path(), no_program._user_root.path()).unwrap(),
        WebSocketConfig::default(),
    );
    let select_auto = send(
        &empty_app,
        "PUT",
        "/api/v1/mode",
        Some(json!({"mode":"auto"})),
    )
    .await;
    assert_eq!(envelope(select_auto, StatusCode::OK).await["code"], "OK");
    assert_eq!(
        envelope(
            send(&empty_app, "POST", "/api/v1/program/play", None).await,
            StatusCode::CONFLICT
        )
        .await["code"],
        "PROGRAM_NOT_LOADED"
    );
}

/**
 * Verify malformed command bodies, unsupported routes and methods receive
 * normalized machine-readable errors.
 */
#[tokio::test]
async fn http_rejects_malformed_requests_with_protocol_envelopes() {
    let machine = server(WebSocketConfig::default()).await;
    let app = router(
        machine.controller.clone(),
        Storage::new(machine._system_root.path(), machine._user_root.path()).unwrap(),
        WebSocketConfig::default(),
    );
    let invalid_json = send(
        &app,
        "POST",
        "/api/v1/mdi/compile",
        Some(json!({"source": "G90", "unexpected":true})),
    )
    .await;
    assert_eq!(
        envelope(invalid_json, StatusCode::BAD_REQUEST).await["code"],
        "INVALID_REQUEST"
    );

    let missing_fields = send(&app, "POST", "/api/v1/program/download", Some(json!({}))).await;
    assert_eq!(
        envelope(missing_fields, StatusCode::BAD_REQUEST).await["code"],
        "INVALID_REQUEST"
    );

    let wrong_content_type = app
        .clone()
        .oneshot(
            Request::post("/api/v1/mdi/compile")
                .header("content-type", "text/plain")
                .body(Body::from("G90"))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(
        envelope(wrong_content_type, StatusCode::BAD_REQUEST).await["code"],
        "INVALID_REQUEST"
    );

    for path in [
        "/api/v1/program/play",
        "/api/v1/program/pause",
        "/api/v1/program/stop",
    ] {
        let response = send(&app, "POST", path, Some(json!({}))).await;
        assert_eq!(
            envelope(response, StatusCode::BAD_REQUEST).await["code"],
            "INVALID_REQUEST",
            "{path} must reject a JSON body"
        );
    }

    let parameterized_json = app
        .clone()
        .oneshot(
            Request::post("/api/v1/mdi/compile")
                .header("content-type", "application/json; charset=utf-8")
                .body(Body::from(json!({"source":"G90 G01 X10 F600"}).to_string()))
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(
        envelope(parameterized_json, StatusCode::OK).await["code"],
        "OK"
    );

    let oversized = send(
        &app,
        "POST",
        "/api/v1/mdi/compile",
        Some(json!({"source": "x".repeat(MAX_SOURCE * 2)})),
    )
    .await;
    let oversized = envelope(oversized, StatusCode::PAYLOAD_TOO_LARGE).await;
    assert_eq!(oversized["status"], "error");
    assert_eq!(oversized["code"], "INVALID_REQUEST");

    let unknown = send(&app, "GET", "/api/v1/not-a-route", None).await;
    assert_eq!(
        envelope(unknown, StatusCode::NOT_FOUND).await["code"],
        "INVALID_REQUEST"
    );
    let wrong_method = send(&app, "DELETE", "/api/v1/state", None).await;
    assert_eq!(
        envelope(wrong_method, StatusCode::METHOD_NOT_ALLOWED).await["code"],
        "INVALID_REQUEST"
    );
}

/**
 * Verify recursive initial snapshots and incremental synchronization for
 * overlapping observations, including dynamic registration and removals.
 */
#[tokio::test]
async fn websocket_observation_batches_changes_and_reports_removed_nodes() {
    let machine = server(WebSocketConfig {
        publish_interval_ms: 10,
        heartbeat_ms: 2_000,
        timeout_ms: 5_000,
    })
    .await;
    let mut socket = connect(machine.address).await;
    let initial = observe(&mut socket, &["/cnc", "/motion", "/cnc/mode"]).await;
    assert_eq!(initial["payload"]["/cnc"]["mode"], "manual");
    assert_eq!(initial["payload"]["/cnc"]["commands"]["play"], false);
    assert_eq!(initial["payload"]["/motion"]["axes"]["X"]["actual"], 0.0);
    assert!(
        initial["payload"].get("/cnc/mode").is_none(),
        "overlapping roots should be deduplicated"
    );

    // Subscribe before the branch exists, then register leaves dynamically.
    // The empty snapshot must not prevent later discovery beneath the root.
    ws_send(
        &mut socket,
        json!({"type":"observe", "paths":["/extension"]}),
    )
    .await;
    let extension_observation = ws_receive(&mut socket).await;
    assert_eq!(extension_observation["payload"]["/cnc"]["mode"], "manual");
    assert_eq!(
        extension_observation["payload"]["/motion"]["axes"]["X"]["actual"],
        0.0
    );
    let registry = machine.controller.registry();
    let first = registry.register("/extension/left", 0_u64).unwrap();
    let second = registry.register("/extension/right", 0_u64).unwrap();
    let extension = ws_until(&mut socket, |message| {
        message["type"] == "sync" && message["payload"]["/extension/left"] == 0
    })
    .await;
    assert_eq!(extension["payload"]["/extension/left"], 0);
    assert_eq!(extension["payload"]["/extension/right"], 0);

    let mut transaction = registry.transaction();
    transaction.set(&first, 1_u64).unwrap();
    transaction.set(&second, 2_u64).unwrap();
    transaction.commit().unwrap();
    let delta = ws_until(&mut socket, |message| {
        message["type"] == "sync" && message["payload"]["/extension/left"] == 1
    })
    .await;
    assert_eq!(delta["payload"]["/extension/left"], 1);
    assert_eq!(delta["payload"]["/extension/right"], 2);

    registry.remove("/extension/left").unwrap();
    let removal = ws_until(&mut socket, |message| {
        message["removed"]
            .as_array()
            .is_some_and(|paths| paths.iter().any(|path| path == "/extension/left"))
    })
    .await;
    assert_eq!(removal["removed"], json!(["/extension/left"]));

    // The parent and child are independently tracked. Removing the parent
    // observation must leave the overlapping child subscription active.
    ws_send(&mut socket, json!({"type":"unobserve", "paths":["/cnc"]})).await;
    let mode = machine.controller.registry().read("/cnc/mode").unwrap();
    assert_eq!(mode, "manual");
    machine.controller.mode(Mode::Auto).unwrap();
    let child_delta = ws_until(&mut socket, |message| {
        message["type"] == "sync" && message["payload"]["/cnc/mode"].as_str() == Some("auto")
    })
    .await;
    assert_eq!(child_delta["payload"]["/cnc/mode"], "auto");
    ws_send(
        &mut socket,
        json!({"type":"unobserve", "paths":["/cnc/mode"]}),
    )
    .await;
    machine.controller.mode(Mode::Manual).unwrap();
    assert!(
        timeout(Duration::from_millis(100), socket.next())
            .await
            .is_err()
    );
}

/**
 * Verify multiple WebSocket clients keep independent observation sets and
 * HTTP command handlers do not send direct broadcasts.
 */
#[tokio::test]
async fn websocket_clients_are_isolated_and_http_state_flows_through_observation() {
    let machine = server(WebSocketConfig {
        publish_interval_ms: 10,
        heartbeat_ms: 2_000,
        timeout_ms: 5_000,
    })
    .await;
    let mut cnc_client = connect(machine.address).await;
    let mut motion_client = connect(machine.address).await;
    let mut unobserved_client = connect(machine.address).await;
    observe(&mut cnc_client, &["/cnc"]).await;
    observe(&mut motion_client, &["/motion"]).await;

    let response = timeout(Duration::from_secs(1), motion_client.next()).await;
    assert!(
        response.is_err(),
        "no unchanged periodic batches should be sent"
    );

    let app = router(
        machine.controller.clone(),
        Storage::new(machine._system_root.path(), machine._user_root.path()).unwrap(),
        WebSocketConfig::default(),
    );
    let changed = send(&app, "PUT", "/api/v1/mode", Some(json!({"mode":"auto"}))).await;
    assert_eq!(envelope(changed, StatusCode::OK).await["code"], "OK");
    assert!(
        timeout(Duration::from_millis(100), unobserved_client.next())
            .await
            .is_err(),
        "HTTP handlers must not broadcast to unobserved connections"
    );
    let observed = ws_until(&mut cnc_client, |message| {
        message["type"] == "sync" && message["payload"]["/cnc/mode"].as_str() == Some("auto")
    })
    .await;
    assert_eq!(observed["payload"]["/cnc/mode"], "auto");
    let unrelated = timeout(Duration::from_millis(100), motion_client.next()).await;
    assert!(
        unrelated.is_err(),
        "a client observing /motion must not receive /cnc changes"
    );
    let fresh = observe(&mut unobserved_client, &["/cnc/mode"]).await;
    assert_eq!(fresh["payload"]["/cnc/mode"], "auto");
}

/**
 * Verify invalid WebSocket protocol messages return machine-readable errors
 * and malformed observation roots do not become active subscriptions.
 */
#[tokio::test]
async fn websocket_protocol_errors_are_structured() {
    let machine = server(WebSocketConfig {
        publish_interval_ms: 10,
        heartbeat_ms: 2_000,
        timeout_ms: 5_000,
    })
    .await;
    let mut socket = connect(machine.address).await;
    ws_send(
        &mut socket,
        json!({"type":"observe", "paths":["relative/path"]}),
    )
    .await;
    assert_eq!(
        ws_receive(&mut socket).await,
        json!({"type":"error", "code":"INVALID_PATH"})
    );
    ws_send(&mut socket, json!({"type":"unknown"})).await;
    assert_eq!(
        ws_receive(&mut socket).await,
        json!({"type":"error", "code":"INVALID_REQUEST"})
    );
}

/**
 * Verify a client that temporarily stops reading receives the latest state
 * after updates coalesce, without requiring every intermediate value.
 */
#[tokio::test]
async fn websocket_slow_observer_recovers_latest_coalesced_state() {
    let machine = server(WebSocketConfig {
        publish_interval_ms: 5,
        heartbeat_ms: 2_000,
        timeout_ms: 5_000,
    })
    .await;
    let registry = machine.controller.registry();
    let value = registry.register("/extension/counter", 0_u64).unwrap();
    let mut socket = connect(machine.address).await;
    observe(&mut socket, &["/extension"]).await;

    for next in 1..=2_000_u64 {
        let mut transaction = registry.transaction();
        transaction.set(&value, next).unwrap();
        transaction.commit().unwrap();
    }

    let latest = ws_until(&mut socket, |message| {
        message["type"] == "sync" && message["payload"]["/extension/counter"] == 2_000
    })
    .await;
    assert_eq!(latest["payload"]["/extension/counter"], 2_000);
}

/**
 * Verify application heartbeat liveness, timeout cleanup, and a reconnect's
 * fresh snapshot after the CNC state changes.
 */
#[tokio::test]
async fn websocket_heartbeat_timeout_and_reconnect_resynchronize() {
    let machine = server(WebSocketConfig {
        publish_interval_ms: 10,
        heartbeat_ms: 30,
        timeout_ms: 180,
    })
    .await;
    let mut socket = connect(machine.address).await;
    let heartbeat = ws_until(&mut socket, |message| message["type"] == "heartbeat").await;
    assert_eq!(heartbeat, json!({"type":"heartbeat"}));
    for _ in 0..3 {
        ws_send(&mut socket, json!({"type":"heartbeat"})).await;
        tokio::time::sleep(Duration::from_millis(55)).await;
    }
    // It is still live after several timeout windows because client heartbeat
    // messages refresh the connection deadline.
    ws_send(
        &mut socket,
        json!({"type":"observe", "paths":["/cnc/mode"]}),
    )
    .await;
    let synchronized = ws_until(&mut socket, |message| message["type"] == "sync").await;
    assert_eq!(synchronized["payload"]["/cnc/mode"], "manual");
    tokio::time::sleep(Duration::from_millis(220)).await;
    let did_close = timeout(Duration::from_secs(1), async {
        loop {
            match socket.next().await {
                None | Some(Err(_)) | Some(Ok(Message::Close(_))) => return true,
                Some(Ok(_)) => continue, // Drain heartbeats queued before timeout.
            }
        }
    })
    .await
    .unwrap();
    assert!(did_close, "server did not close a timed-out client");

    machine.controller.mode(Mode::Auto).unwrap();
    let mut reconnected = connect(machine.address).await;
    let snapshot = observe(&mut reconnected, &["/cnc/mode"]).await;
    assert_eq!(snapshot["payload"]["/cnc/mode"], "auto");
    machine.task.abort();
}
