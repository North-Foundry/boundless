use std::sync::Arc;

use boundless_runtime::{Diagnostic, Program, compile};

/**
 * Compile a program for one dynamically named linear axis.
 */
fn one_axis(source: &str) -> Result<Program, Diagnostic> {
    compile(&["SLIDE".into()], source)
}

/**
 * Require the immutable program contract at compile time.
 */
fn require_send_sync<T: Send + Sync>() {}

/**
 * Programs can cross threads and retain no borrowed source/configuration.
 */
#[test]
fn program_is_immutable_send_sync_and_source_independent() {
    require_send_sync::<Program>();
    let mut axes = vec!["SLIDE".to_owned()];
    let mut source = "G91\nG01 SLIDE2 F60".to_owned();
    let program = Arc::new(compile(&axes, &source).unwrap());
    axes.clear();
    source.clear();
    std::thread::spawn(move || drop(program)).join().unwrap();
}

/**
 * Dynamic names, compact syntax, case, and standard comments are accepted.
 */
#[test]
fn standard_dialect_accepts_dynamic_names_and_modal_blocks() {
    one_axis("; comment\rg91\r\ng01slide1f60 (step)\nSLIDE2\nF120\nG90 SLIDE0").unwrap();
}

/**
 * Unsupported dialect words fail with exact one-based word locations.
 */
#[test]
fn diagnostics_preserve_source_locations() {
    let cases = [
        ("\n  G02 SLIDE1", "gcode.unknown_instruction", 2, 3),
        ("G01 SLIDE1 F60\n  Q2", "gcode.unknown_instruction", 2, 3),
        (
            "\nG01 SLIDE1 SLIDE2 F60",
            "gcode.duplicate_parameter",
            2,
            12,
        ),
        ("G01 SLIDE1 F0", "boundless.gcode.invalid_feed_rate", 1, 12),
        (
            "G01 SLIDE1 F0\nG02 SLIDE1",
            "boundless.gcode.invalid_feed_rate",
            1,
            12,
        ),
        ("G01 SLIDE1 F-1", "boundless.gcode.invalid_feed_rate", 1, 12),
        ("\n  G01 SLIDE", "gcode.syntax", 2, 7),
    ];
    for (source, code, line, column) in cases {
        let error = one_axis(source).err().unwrap();
        assert_eq!(error, Diagnostic { code, line, column }, "{source:?}");
    }
}

/**
 * Invalid names, duplicate normalized addresses, and reserved names fail setup.
 */
#[test]
fn axis_configuration_is_validated() {
    for names in [
        vec![],
        vec!["X", "X"],
        vec!["X", "x"],
        vec!["F"],
        vec!["G"],
        vec!["X1"],
        vec![" X"],
        vec![""],
    ] {
        let axes = names.into_iter().map(str::to_owned).collect::<Vec<_>>();
        let error = compile(&axes, "").err().unwrap();
        assert_eq!(
            error,
            Diagnostic {
                code: "runtime.invalid_axes",
                line: 0,
                column: 0
            }
        );
    }
}

/**
 * Empty input is valid; unsupported or conflicting instructions are explicit.
 */
#[test]
fn empty_input_and_modal_conflicts() {
    one_axis("").unwrap();
    one_axis("(nothing)\n; comment").unwrap();
    assert_eq!(
        one_axis("G90 G91").err().unwrap().code,
        "gcode.modal_conflict"
    );
    assert!(one_axis("G00 SLIDE1").is_err());
    assert!(one_axis("M30").is_err());
    assert!(one_axis("SLIDE1 F60").is_err());
}
