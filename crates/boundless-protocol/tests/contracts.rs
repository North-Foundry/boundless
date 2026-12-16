use boundless_protocol::http::v1::Envelope;
use boundless_protocol::http::v1::websocket::{ClientMessage, ServerMessage};
use serde_json::json;

/**
 * Distinguish an explicit null from an omitted payload or an empty removal list.
 */
#[test]
fn nullable_payload() {
    let acknowledgement = Envelope {
        status: "ok",
        code: "OK",
        payload: None,
    };
    assert_eq!(json!(acknowledgement), json!({"status":"ok","code":"OK"}));

    let envelope = Envelope {
        status: "ok",
        code: "OK",
        payload: Some(json!(null)),
    };
    assert_eq!(
        json!(envelope),
        json!({"status":"ok","code":"OK","payload":null})
    );
    let batch = ServerMessage::Sync {
        payload: [("/custom/a".into(), json!(null))].into(),
        removed: vec!["/custom/b".into()],
    };
    assert_eq!(
        json!(batch),
        json!({"type":"sync","payload":{"/custom/a":null},"removed":["/custom/b"]})
    );

    let snapshot = ServerMessage::Sync {
        payload: [("/custom/a".into(), json!(null))].into(),
        removed: Vec::new(),
    };
    assert_eq!(
        json!(snapshot),
        json!({"type":"sync","payload":{"/custom/a":null}})
    );
}

/**
 * No execution commands or unrelated arguments on the state connection.
 */
#[test]
fn observations_only() {
    for message in [
        json!({"type":"play"}),
        json!({"type":"observe","paths":["/"],"extra":1}),
        json!({"type":"observe","paths":"/"}),
    ] {
        assert!(serde_json::from_value::<ClientMessage>(message).is_err());
    }
}

/**
 * Accept the heartbeat tag and reject a heartbeat with additional fields.
 */
#[test]
fn heartbeat_has_no_fields() {
    assert!(matches!(
        serde_json::from_str::<ClientMessage>(r#"{"type":"heartbeat"}"#),
        Ok(ClientMessage::Heartbeat)
    ));
    assert!(
        serde_json::from_str::<ClientMessage>(r#"{"type":"heartbeat","paths":["/"]}"#).is_err()
    );
}
