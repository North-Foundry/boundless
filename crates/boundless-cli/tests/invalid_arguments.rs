use std::process::Command;

/**
 * Reject legacy invocations, duplicate options and invalid machine settings.
 */
#[test]
fn rejects_invalid_settings() {
    for args in [
        &["simulate"][..],
        &["simulate", "demo", "--output", "old.csv"],
        &["simulate", "linear", "--from", "0"],
        &["simulate", "p.nc", "--cycle-ms", "0"],
        &["simulate", "p.nc", "--cycle-ms", "51"],
        &["simulate", "p.nc", "--timeout-ms", "-1"],
        &["simulate", "p.nc", "--axes", "X,,Z"],
        &["simulate", "p.nc", "--overwrite"],
        &["simulate", "p.nc", "--out=a", "--out=b"],
        &["simulate", "p.nc", "--out", "--overwrite"],
    ] {
        let output = Command::new(env!("CARGO_BIN_EXE_boundless"))
            .args(args)
            .output()
            .unwrap();
        assert_eq!(output.status.code(), Some(2), "{args:?}");
        assert!(String::from_utf8_lossy(&output.stderr).contains("error:"));
    }
}

/**
 * Advertise only the production program command and retain version reporting.
 */
#[test]
fn help_and_version() {
    for args in [&["simulate", "--help"][..], &["--help"], &["--version"]] {
        let output = Command::new(env!("CARGO_BIN_EXE_boundless"))
            .args(args)
            .output()
            .unwrap();
        assert!(output.status.success());
        let text = String::from_utf8(output.stdout).unwrap();
        assert!(text.contains(if args == ["--version"] {
            env!("CARGO_PKG_VERSION")
        } else {
            "simulate PROGRAM.nc"
        }));
    }
}
